"""Own process groups only. Commands are argv lists and never pass a shell."""
from datetime import datetime
import os
from pathlib import Path
import shlex
import signal
import subprocess
import threading
import time
import uuid

from PyQt5.QtCore import QObject, QTimer, pyqtSignal


def _proc_stat(pid, proc_root=Path('/proc')):
    """Return (state, pgrp, session, start_time) for a Linux PID, or None."""
    try:
        fields = Path(proc_root, str(pid), 'stat').read_text().rsplit(')', 1)[1].split()
        return fields[0], int(fields[2]), int(fields[3]), int(fields[19])
    except (OSError, ValueError, IndexError):
        return None


def _session_pids(pgid, min_start_time=None, proc_root=Path('/proc')):
    """Return live non-zombie PIDs belonging to our Popen process group/session."""
    if pgid is None:
        return []
    try:
        entries = list(Path(proc_root).iterdir())
    except OSError:
        try:
            os.killpg(pgid, 0)
            return [pgid]
        except ProcessLookupError:
            return []
        except PermissionError:
            return [pgid]
    alive = []
    for entry in entries:
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        info = _proc_stat(pid, proc_root)
        if info is None:
            continue
        state, pgrp, session, start_time = info
        if state == 'Z':
            continue
        if pgrp != pgid and session != pgid:
            continue
        if min_start_time is not None and start_time < min_start_time:
            continue
        alive.append(pid)
    return alive


class ManagedProcess(QObject):
    changed = pyqtSignal()
    line = pyqtSignal(str)

    def __init__(self, name, parent=None, *, sigterm_after_s=5.0, sigkill_after_s=8.0):
        super().__init__(parent)
        self.name = name
        self.sigterm_after_s = float(sigterm_after_s)
        self.sigkill_after_s = max(float(sigkill_after_s), self.sigterm_after_s + 0.5)
        self.proc = None
        self.pgid = None
        self._leader_start_time = None
        self._leader_exited = False
        self.stopping = False
        self.stop_time = 0.
        self.terminated = False
        self.killed = False
        self.returncode = None
        self.argv = []
        self.log_path = None
        self.reader = None
        self.timer = QTimer(self)
        self.timer.setInterval(200)
        self.timer.timeout.connect(self.poll)

    def _group_pids(self):
        if self.pgid is None:
            return []
        return _session_pids(self.pgid, self._leader_start_time)

    def _signal_group(self, sig):
        if self.pgid is None:
            return
        try:
            os.killpg(self.pgid, sig)
        except (ProcessLookupError, PermissionError):
            pass
        for pid in self._group_pids():
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass

    @property
    def running(self):
        if self.proc is None:
            return False
        if self.proc.poll() is None:
            return True
        if self.pgid is not None:
            if self._group_pids():
                return True
            self.pgid = None
        return False

    def start(self, argv):
        if self.running:
            raise RuntimeError('该进程已在运行')
        self.argv = list(argv)
        folder = Path.home() / '.ros/log/openarmx_manager'
        folder.mkdir(parents=True, exist_ok=True)
        self.log_path = folder / (datetime.now().strftime('%Y%m%d_%H%M%S_') + self.name + '_' + uuid.uuid4().hex[:6] + '.log')
        self.line.emit('$ ' + shlex.join(argv))
        self.proc = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     start_new_session=True, text=True, bufsize=1)
        self.pgid = self.proc.pid
        stat = _proc_stat(self.proc.pid)
        self._leader_start_time = stat[3] if stat is not None else None
        self._leader_exited = False
        self.returncode = None
        self.stopping = self.terminated = self.killed = False
        process, path = self.proc, self.log_path
        def read():
            try:
                with path.open('w') as log:
                    for line in process.stdout:
                        log.write(line)
                        log.flush()
                        self.line.emit(line.rstrip())
            finally:
                try:
                    process.stdout.close()
                except Exception:
                    pass
        self.reader = threading.Thread(target=read, daemon=True)
        self.reader.start()
        self.timer.start()
        self.changed.emit()

    def stop(self, force=False):
        if not self.running:
            return
        if self.stopping:
            if force and not self.killed:
                self.killed = True
                self._signal_group(signal.SIGKILL)
                self.line.emit('已向本 GUI 的进程组发送 SIGKILL 强制清理残留进程。')
                self.changed.emit()
            return
        # No pkill, killall, or graph-discovered PIDs: only our Popen session.
        self.stopping = True
        self.stop_time = time.monotonic()
        self._signal_group(signal.SIGINT)
        self.line.emit('正在请求停止：SIGINT。停止控制栈可能失去电机保持力。')
        self.changed.emit()

    def poll(self):
        if self.proc is None:
            return
        leader_alive = self.proc.poll() is None
        if not leader_alive and not self._leader_exited:
            self._leader_exited = True
            self.returncode = self.proc.returncode
        remaining = [] if leader_alive else self._group_pids()
        if not leader_alive and not remaining:
            self.pgid = None
            self.stopping = False
            self.timer.stop()
            self.line.emit('进程已退出，退出码：' + str(self.returncode))
            self.changed.emit()
            return
        if not leader_alive and remaining and not self.stopping:
            # Top-level ros2 run / ros2 launch wrapper exited while child nodes
            # in its session survived. Clean up the remaining session members.
            self.stopping = True
            self.stop_time = time.monotonic()
            self._signal_group(signal.SIGINT)
            self.line.emit('主进程已退出但进程组仍有残留子进程 ' + str(remaining) + '，正在发送 SIGINT 清理。')
            self.changed.emit()
            return
        if self.stopping:
            elapsed = time.monotonic() - self.stop_time
            if not self.terminated and elapsed >= self.sigterm_after_s:
                self.terminated = True
                self._signal_group(signal.SIGTERM)
                self.line.emit('SIGINT 等待超时，已向本 GUI 的进程组发送 SIGTERM；如仍未退出将强制终止。')
                self.changed.emit()
            elif not self.killed and elapsed >= self.sigkill_after_s:
                self.killed = True
                self._signal_group(signal.SIGKILL)
                self.line.emit('SIGTERM 等待超时，已向本 GUI 的进程组发送 SIGKILL 强制清理残留进程。')
                self.changed.emit()
