"""Stop a user-confirmed OpenArmX launch without blocking the GUI."""
from PySide6.QtCore import QThread, Signal

from openarmx_manager.utils.ros_control_interlock import stop_openarmx_launch


class RosLaunchStopWorker(QThread):
    result = Signal(bool, str)

    def __init__(self, launches, parent=None):
        super().__init__(parent)
        self.launches = tuple(launches)

    def run(self):
        messages = []
        success = True
        for launch in self.launches:
            try:
                messages.append(stop_openarmx_launch(launch.pid, expected=launch))
            except Exception as exc:
                success = False
                messages.append(f'PID {launch.pid}：{exc}')
        self.result.emit(success, '\n'.join(messages))
