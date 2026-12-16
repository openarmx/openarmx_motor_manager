#!/usr/bin/env python3
"""JSON-lines adapter reusing the existing ROS console schema/backend/process.

Runs in ROS's Python with PyQt5, isolated from the PySide6 motor application.
No motion command publishers are exposed by this adapter.
"""
import dataclasses
import json
import math
import os
from pathlib import Path
import signal
import sys
import shutil
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

# Ensure openarmx_manager package root is importable under system ROS Python.
_package_root = str(Path(__file__).resolve().parents[2])
if _package_root not in sys.path:
    sys.path.insert(0, _package_root)
from PyQt5.QtCore import QCoreApplication, QSocketNotifier, QTimer
from openarmx_manager.ros_backend.backend import RosWorker, full_name
from openarmx_manager.ros_backend.process import ManagedProcess
from openarmx_manager.ros_backend.schema import (
    bridge_fields, vr_mapper_fields,
    control_start_fields, fpc_fields,
    relevant, ros_text, share, validate_launch)
from openarmx_manager.ros_backend.monitor import decode_state


class ConsoleWorker(RosWorker):
    """Graph inspection and subscriptions stay on the ROS worker thread."""
    def __init__(self):
        # Manager console only consumes graph/telemetry/services (not high-rate plot streams).
        super().__init__(observe_streams=False, telemetry_interval_s=1.0, spin_timeout_s=0.05)

    def watch(self):
        super().watch()
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String
        self.subscriptions.append(self.node.create_subscription(
            String, full_name(self.namespace, 'robot_description'),
            lambda msg: self.details.update(console_model=bool(msg.data)),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))

    def publish_telemetry(self):
        from rclpy.action.graph import get_action_names_and_types
        self.details['console_actions'] = get_action_names_and_types(self.node)
        self.details['console_action_servers'] = []
        self.details['console_action_clients'] = []
        publishers = []
        for side in ('left', 'right'):
            topics = []
            for controller in ('forward_position_controller', 'forward_velocity_controller'):
                for suffix in ('commands', 'joint_reference', 'mit_full_commands'):
                    topics.append(side + '_' + controller + '/' + suffix)
            topics.append(side + '_joint_trajectory_controller/cartesian_reference')
            for suffix in ('target_pose', 'target_twist', 'target_wrench'):
                topics.append(side + '_cartesian_controller/' + suffix)
            for relative_topic in topics:
                topic = full_name(self.namespace, relative_topic)
                for info in self.node.get_publishers_info_by_topic(topic):
                    if info.node_name not in (
                        side + '_mit_trajectory_adapter',
                        side + '_controller_mux',
                        'openarmx_cartesian_vr_adapter',
                        'vr_cartesian_rt_mapper',
                        'openarmx_cartesian_jog_panel_tf_node',
                    ):
                        publishers.append(dict(topic=topic, node=full_name(info.node_namespace, info.node_name)))
        self.details['console_publishers'] = publishers
        super().publish_telemetry()


def emit(event, **data):
    print(json.dumps(dict(event=event, **data), ensure_ascii=False, default=str), flush=True)


class Backend:
    def __init__(self, app, namespace):
        self.app = app
        self.namespace = namespace.strip('/')
        self.fields = control_start_fields()
        self.runtime_fields = fpc_fields()
        self.pipeline_fields = {
            'bridge': bridge_fields(),
            'ik': vr_mapper_fields(),
            'vr_mapper': vr_mapper_fields(),
        }
        self.pipeline_deadlines = {}
        self.stop_receiver = False
        self.worker = ConsoleWorker()
        self.worker.namespace = self.namespace
        self.worker.graph.connect(self.graph)
        self.worker.result.connect(self.result)
        self.worker.telemetry.connect(self.telemetry)
        self.worker.error.connect(lambda s: emit('error', reason=s))
        self.processes = {k: ManagedProcess('motor_manager_' + k) for k in ('control', 'ctc', 'moveit', 'bridge', 'ik')}
        self._process_states = {k: False for k in self.processes}
        for key, process in self.processes.items():
            process.line.connect(lambda line, key=key: emit('log', line='[' + key + '] ' + line))
            process.changed.connect(lambda key=key: self.process_changed(key))
        self.nodes = []
        self.last_graph = 0.
        self.details = {}
        self.latest_modes = {}
        self.controllers = {}
        self.controllers_at = 0.
        self.models = {}
        self.settings = {}
        self.jobs = {}
        self.parameter_values = {}
        self.stop_all = False
        self.quitting = False
        self._signal_shutdown = False
        self.start_deadline = 0.
        self.control_ik_started = False
        self._ctc_auto_started = False
        self.owned_ik_nodes = set()
        self._buffer = b''
        self.temporary = []
        self.notifier = QSocketNotifier(sys.stdin.fileno(), QSocketNotifier.Read)
        self.notifier.activated.connect(self.input)
        self.timer = QTimer()
        self.timer.setInterval(1000)
        self.timer.timeout.connect(self.tick)
        self.timer.start()
        self._signal_timer = QTimer()
        self._signal_timer.setInterval(150)
        self._signal_timer.timeout.connect(self._check_signal_shutdown)
        self._signal_timer.start()
        self.worker.start()
        emit('ready', fields=[dataclasses.asdict(f) for f in self.fields],
             runtime_fields=[dataclasses.asdict(f) for f in self.runtime_fields],
             pipeline_fields={k: [dataclasses.asdict(f) for f in v] for k,v in self.pipeline_fields.items()},
             ik_presets={},
             response_presets={})

    def input(self):
        chunk = os.read(sys.stdin.fileno(), 65536)
        if not chunk:
            self.notifier.setEnabled(False)
            self.quitting = self.stop_all = True
            self.stop()
            return
        self._buffer += chunk
        while b'\n' in self._buffer:
            row, self._buffer = self._buffer.split(b'\n', 1)
            try:
                self.handle(json.loads(row))
            except Exception as error:
                emit('error', reason=str(error))

    def graph(self, nodes):
        self.nodes = nodes
        self.last_graph = time.monotonic()
        if full_name(self.namespace, 'controller_manager') not in nodes:
            self.controllers.clear()
            self.models.clear()
            self.parameter_values.clear()
        emit('graph', nodes=nodes)

    def telemetry(self, values):
        self.details = values
        self.actions = values.get('console_actions', [])
        self.models = {'robot_description': bool(values.get('console_model'))} if full_name(self.namespace, 'controller_manager') in self.nodes else {}
        modes = {}
        for side in ('left', 'right'):
            raw = values.get(side + '_state')
            if raw and time.monotonic() - raw[1] < 2:
                data = decode_state(raw[0])
                if 'error' not in data:
                    modes[side] = dict(mode=data['mode'], dt=data['dt'], controller=raw[2], active=data['active'], input=data['input'])
        self.latest_modes = modes
        emit('snapshot', controllers=self.controllers, modes=modes, models=self.models,
             plugins=values.get('hardware_plugins', []),
             nodes=self.nodes, graph_age=time.monotonic() - self.last_graph,
             actions=getattr(self, 'actions', []),
             action_servers=values.get('console_action_servers', []),
             action_clients=values.get('console_action_clients', []),
             publishers=values.get('console_publishers', []),
             joints=values.get('joints', {}),
             pipeline={k:values[k] for k in ('left_pose','right_pose','left_grip','right_grip','active_configuration') if k in values},
             active_configuration=values.get('active_configuration',''))

    def handle(self, job):
        action = job['action']
        if action == 'start_control':
            self.start_control(job['values'])
        elif action == 'start_moveit':
            self.start_moveit(job['values'])
        elif action == 'stop_control':
            if any(p.running for p in self.processes.values()):
                self.stop_all = True
                self.stop()
                for key in self.processes:
                    if self.processes[key].running:
                        self.process_changed(key)
            else:
                self.stop_all = False
                for key in self.processes:
                    self.process_changed(key)
        elif action == 'stop_moveit':
            self.processes['moveit'].stop()
        elif action in ('start_bridge', 'start_ik'):
            self.start_pipeline(action.split('_',1)[1], job['values'])
        elif action in ('stop_bridge', 'stop_ik'):
            kind = action.split('_',1)[1]
            if kind == 'bridge':
                if self.processes['ik'].running:
                    self.stop_receiver = True
                    self.processes['ik'].stop()
                    self.process_changed('bridge')
                else:
                    self.stop_receiver = False
                    self.processes['bridge'].stop()
            else:
                self.processes['ik'].stop()
        elif action in ('read_pipeline','set_pipeline'):
            self.pipeline_parameters(job)
        elif action == 'focus_rviz':
            self.focus_rviz()
        elif action in ('read', 'set'):
            target = job['target']
            # Whitelist only current namespace FPC nodes, no arbitrary node writes.
            if target not in self.fpc_targets():
                raise ValueError('目标不在当前机器人已发现的 Forward 控制器中。')
            params = {f.name: f for f in self.runtime_fields}
            payload = dict(target=target)
            if action == 'read':
                payload['names'] = list(params) + ['control_mode', 'velocity_law']
            else:
                if not job.get('values') or any(k not in params for k in job['values']):
                    raise ValueError('只允许提交已支持的 FPC 参数。')
                actual = self.parameter_values.get(target, {})
                if not actual or 'control_mode' not in actual:
                    raise ValueError('请先读取当前控制器实际参数。')
                context = dict(actual, **job['values'])
                if any(k not in actual or not relevant('fpc', k, context) for k in job['values']):
                    raise ValueError('参数不适用于当前实际控制模式。')
                payload['values'] = {k: params[k].parse(v) for k, v in job['values'].items()}
            token = self.worker.submit(action, **payload)
            self.jobs[token] = dict(event='parameters', request=job.get('request'), target=target)
        elif action == 'shutdown':
            if any(p.running for p in self.processes.values()):
                raise RuntimeError('请先安全停止本软件启动的控制栈和 MoveIt。')
            self.finish()
        else:
            raise ValueError('不支持的后台操作。')

    def pipeline_target(self, kind):
        if kind not in self.pipeline_fields:
            raise ValueError('未知输入或 VR 映射模块。')
        if kind == 'bridge':
            return full_name(self.namespace, 'openarmx_teleop_bridge_vr_node')
        return full_name(self.namespace, 'vr_cartesian_rt_mapper')

    def pipeline_parameters(self, job):
        kind = job['kind']
        target = self.pipeline_target(kind)
        if time.monotonic()-self.last_graph > 3.5 or target not in self.nodes:
            raise RuntimeError('目标节点不在线或发现信息陈旧。')
        field_kind = 'vr_mapper' if kind == 'ik' else kind
        params = {f.name:f for f in self.pipeline_fields[field_kind]}
        action = 'read' if job['action'] == 'read_pipeline' else 'set'
        payload = dict(target=target)
        if action == 'read':
            payload['names'] = list(params)
        else:
            if kind != 'ik':
                raise ValueError('输入节点参数只读；修改启动配置后重启输入节点。')
            changes = job.get('values', {})
            actual = self.parameter_values.get(target, {})
            if not changes or any(k not in params or k not in actual for k in changes):
                raise ValueError('请先读取实际参数，仅能修改已读取的受支持参数。')
            for side in ('left','right'):
                grip = self.details.get(side+'_grip')
                if grip and time.monotonic()-grip[1]<1 and grip[0] > actual.get('grip_threshold',.5):
                    raise RuntimeError('请释放两侧 Grip 并结束按键动作后应用。')
            payload['values'] = {k:params[k].parse(v) for k,v in changes.items()}
        token = self.worker.submit(action, **payload)
        self.jobs[token] = dict(event='pipeline_parameters',kind=kind,request=job.get('request'),target=target)

    def check_ik_format(self, values):
        if values.get('output_format') != 'legacy_position':
            return
        modes = [v.get('control_mode') for target,v in self.parameter_values.items() if target in self.fpc_targets()]
        modes += [d.get('mode') for d in self.latest_modes.values()]
        if not modes or any(str(mode).lower() not in ('mit','csp') for mode in modes):
            raise ValueError('Speed 或模式未知时不能使用 legacy_position，请选 joint_reference。')

    def start_pipeline(self, kind, supplied):
        if kind == 'ik':
            self.settings['ik_backend'] = 'vr_cartesian_rt_mapper'
            target = full_name(self.namespace, 'vr_cartesian_rt_mapper')
        else:
            target = self.pipeline_target(kind)
        if time.monotonic()-self.last_graph > 3.5:
            raise RuntimeError('ROS 发现尚未就绪。')
        node_present = target in self.nodes
        if kind == 'ik' and target in self.owned_ik_nodes and not self.processes['ik'].running:
            node_present = False
        if self.processes[kind].running or node_present:
            raise RuntimeError('目标节点已经运行；请读取实际参数，避免重复启动。')
        if kind == 'ik':
            values = {f.name:f.parse(supplied.get(f.name,f.default)) for f in self.pipeline_fields['vr_mapper']}
            values['arm_selection'] = supplied.get('arm_selection', self.settings.get('arm_selection', 'both'))
            if time.monotonic()-self.controllers_at > 3:
                raise RuntimeError('活动控制器状态陈旧。')
            active = [n for n, state in self.controllers.items()
                      if n.endswith('_cartesian_controller') and (
                          state == 'active' or
                          (self.settings.get('execution') == 'unified' and state == 'inactive')
                      )]
            if not active:
                raise RuntimeError('请先启动 Unified (四合一) 或 Cartesian RT (250Hz 笛卡尔实时) 控制栈并等待控制器就绪。')
            sides = [side for side in ('left', 'right') if any(n.startswith(side + '_') for n in active)]
            values['arm_selection'] = 'both' if len(sides) == 2 else sides[0]
            conflicts = [full_name(self.namespace,n) for n in
                         ('vr_cartesian_rt_mapper',
                          'left_mit_controller','right_mit_controller','move_group')]
            external_conflicts = [n for n in conflicts if n in self.nodes and n not in self.owned_ik_nodes]
            publishers = [p for p in self.details.get('console_publishers', [])
                          if p.get('node') not in self.owned_ik_nodes]
            if self.processes['moveit'].running or external_conflicts or publishers:
                raise RuntimeError('已有 VR 映射/MoveIt/其他实时命令源，请先停止原命令源。')
            import yaml
            with tempfile.NamedTemporaryFile(mode='w', prefix='openarmx_manager_vr_mapper_', suffix='.yaml', delete=False) as f:
                yaml.safe_dump({'/**': {'ros__parameters': values}}, f, allow_unicode=True)
                self.temporary.append(f.name)
            args = ['ros2', 'run', 'openarmx_cartesian_vr_adapter', 'vr_cartesian_rt_mapper',
                    '--ros-args', '--params-file', f.name]
        else:
            values = {f.name:f.parse(supplied.get(f.name,f.default)) for f in self.pipeline_fields[kind]}
            validate_launch(kind, values)
            bridge_params = {key: value for key, value in values.items() if relevant(kind, key, values)}
            ns_arg = self.namespace.strip('/')
            # Always bundle lightweight vr_cartesian_rt_mapper together with openarmx_teleop_bridge_vr_node
            # so VR teleoperation works seamlessly in unified and cartesian_rt regardless of startup order.
            response_mode = str(self.settings.get('cartesian_response_mode', 'precision') or 'precision')
            mapper_params = {
                'arm_selection': self.settings.get('arm_selection', 'both') or 'both',
                'base_frame': 'openarmx_body_link0',
                'control_rate': 250.0,
                'input_timeout_s': 0.20,
                'grip_threshold': 0.5,
                'soft_start_s': 0.05 if response_mode == 'fast' else 0.30,
                'vr_jump_guard_enable': True,
                'max_vr_jump_pos_m': 0.12,
                'max_vr_jump_rot_rad': 0.60,
                'gripper_enable': True,
                'gripper_topic_suffix': 'gripper_controller/commands',
            }
            source = (
                'from launch import LaunchDescription\n'
                'from launch_ros.actions import Node\n'
                'def generate_launch_description():\n'
                '    ns = ' + repr(ns_arg) + '\n'
                '    return LaunchDescription([\n'
                '        Node(package="openarmx_teleop_bridge_vr", executable="openarmx_teleop_bridge_vr_node",\n'
                '             name="openarmx_teleop_bridge_vr_node", namespace=ns,\n'
                '             parameters=[' + repr(bridge_params) + '], output="screen"),\n'
                '        Node(package="openarmx_cartesian_vr_adapter", executable="vr_cartesian_rt_mapper",\n'
                '             name="vr_cartesian_rt_mapper", namespace=ns,\n'
                '             parameters=[' + repr(mapper_params) + '], output="screen"),\n'
                '    ])\n'
            )
            with tempfile.NamedTemporaryFile(mode='w', prefix='openarmx_vr_bridge_', suffix='.launch.py', delete=False) as f:
                f.write(source)
                self.temporary.append(f.name)
            args = ['ros2', 'launch', f.name]
        if self.namespace and kind != 'bridge':
            args += ['-r', '__ns:=/' + self.namespace]
        self.pipeline_deadlines[kind] = time.monotonic() + 30
        try:
            self.processes[kind].start(args)
            if kind == 'ik':
                # Record ownership only after Popen succeeds.  A failed
                # launch must not make a later external node look reusable.
                self.owned_ik_nodes.add(target)
        except Exception:
            self.pipeline_deadlines.pop(kind, None)
            raise

    def fpc_targets(self):
        allowed = {full_name(self.namespace, s + '_' + c) for s in ('left', 'right')
                   for c in ('forward_position_controller', 'forward_velocity_controller',
                             'mit_joint_trajectory_controller', 'mit_cartesian_trajectory_controller')}
        return [n for n in self.nodes if n in allowed]

    def focus_rviz(self):
        tool = shutil.which('xdotool')
        if not tool:
            raise RuntimeError('当前系统没有 xdotool，可从桌面窗口列表切换到 RViz。')
        groups = {p.proc.pid for p in self.processes.values() if p.running}
        found = subprocess.run([tool, 'search', '--onlyvisible', '--class', '[Rr][Vv][Ii][Zz]'],
                               capture_output=True, text=True, timeout=2)
        for window in found.stdout.split():
            pid = subprocess.run([tool, 'getwindowpid', window], capture_output=True, text=True, timeout=1)
            try:
                if os.getpgid(int(pid.stdout.strip())) not in groups:
                    continue
            except (ValueError, ProcessLookupError):
                continue
            subprocess.run([tool, 'windowactivate', window], check=True, timeout=2)
            emit('log', line='已聚焦本实例 RViz。')
            return
        raise RuntimeError('没有找到本实例的可见 RViz 窗口；请检查启动时是否勾选 RViz。')

    def start_control(self, values):
        if (self.processes['control'].running or self.processes['moveit'].running
                or self.start_deadline or self.stop_all):
            raise RuntimeError('当前实例控制栈/MoveIt正在运行或启动。')
        from importlib.util import spec_from_file_location, module_from_spec
        builder_path = Path(__file__).resolve().parents[1] / 'utils/modular_launch_builder.py'
        spec_b = spec_from_file_location('openarmx_modular_launch_builder', builder_path)
        mod_b = module_from_spec(spec_b)
        sys.modules[spec_b.name] = mod_b
        spec_b.loader.exec_module(mod_b)
        mod_cfg = mod_b.normalize_modular_config(values.get('modular_config'))
        if mod_cfg['topology'] in ('solo_left_gripper', 'solo_right_gripper'):
            values_copy = dict(values, namespace=self.namespace)
            launch_spec = mod_b.build_modular_launch_spec(values_copy)
            if time.monotonic() - self.last_graph > 3.5:
                raise RuntimeError('节点发现尚未就绪，请稍后重试。')
            target_manager = full_name(self.namespace, 'controller_manager')
            if target_manager in self.nodes:
                raise RuntimeError('当前命名空间已有控制栈，禁止重复启动：' + target_manager)
            if not values_copy.get('use_fake_hardware', True):
                interlock_path = Path(__file__).resolve().parents[1] / 'utils/ros_control_interlock.py'
                spec_i = spec_from_file_location('motor_manager_interlock', interlock_path)
                mod_i = module_from_spec(spec_i)
                sys.modules[spec_i.name] = mod_i
                spec_i.loader.exec_module(mod_i)
                target_channels = mod_b.target_can_channels(values_copy)
                state = mod_i.control_interlock_state(channels=target_channels)
                if state.blocked:
                    raise RuntimeError(state.reason)
            source = (
                'from launch import LaunchDescription\n'
                'from launch.actions import IncludeLaunchDescription\n'
                'from launch.launch_description_sources import PythonLaunchDescriptionSource\n'
                'def generate_launch_description():\n'
                '    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(' +
                repr(str(share('openarmx_bringup', launch_spec.launch_rel_path))) +
                '), launch_arguments=' + repr(launch_spec.arguments) + '.items())])\n'
            )
            with tempfile.NamedTemporaryFile(mode='w', prefix='openarmx_solo_gripper_', suffix='.launch.py', delete=False) as f:
                f.write(source)
                self.temporary.append(f.name)
            self.controllers.clear()
            self.parameter_values.clear()
            self.settings = dict(values_copy, expected_controllers=list(launch_spec.expected_controllers))
            self.control_ik_started = False
            self.start_deadline = time.monotonic() + 95
            try:
                fake_arg = 'use_fake_hardware:=' + ros_text(bool(values_copy.get('use_fake_hardware', True)))
                self.processes['control'].start(['ros2', 'launch', f.name, fake_arg])
            except Exception:
                self.start_deadline = 0.
                raise
            return
        launch_rviz = bool(values.get('launch_rviz', False))
        ik_parameters = dict(values.get('ik_parameters', {}))
        ctc_validation_mode = str(values.get('ctc_validation_mode', 'strict') or 'strict').strip().lower()
        if ctc_validation_mode not in ('strict', 'best_effort'):
            ctc_validation_mode = 'strict'
        # ``ik_backend`` belonged to an older combined form.  Some installed
        # schemas may still expose it, and older preferences may still carry
        # its value, so guard this boundary as well as the source schema.
        control_fields = [f for f in self.fields if f.name != 'ik_backend']
        values = {f.name: f.parse(values.get(f.name, f.default)) for f in control_fields}
        values['launch_rviz'] = launch_rviz
        values['namespace'] = self.namespace
        validate_launch('control', values)
        if time.monotonic() - self.last_graph > 3.5:
            raise RuntimeError('节点发现尚未就绪，请稍后重试。')
        target_manager = full_name(self.namespace, 'controller_manager')
        if target_manager in self.nodes:
            raise RuntimeError('当前命名空间已有控制栈，禁止重复启动：' + target_manager)
        if not values['use_fake_hardware']:
            # UI performs per-axis fresh readback gate; backend still checks CAN/process ownership.
            path = Path(__file__).resolve().parents[1] / 'utils/ros_control_interlock.py'
            spec = spec_from_file_location('motor_manager_interlock', path)
            mod = module_from_spec(spec)
            sys.modules[spec.name] = mod
            spec.loader.exec_module(mod)
            target_channels = mod_b.target_can_channels(dict(values, modular_config=mod_cfg))
            state = mod.control_interlock_state(channels=target_channels)
            if state.blocked:
                raise RuntimeError(state.reason)
        selected = {k: ros_text(v) for k, v in values.items()
                    if relevant('control_start', k, values) or k == 'namespace'}
        if selected.get('description_package') == 'openarmx_description':
            selected['description_package'] = 'openarmx_integrated_description'
        selected['launch_rviz'] = ros_text(bool(values.get('launch_rviz', False)))
        if values.get('execution') in ('unified', 'cartesian'):
            selected['cartesian_validation_mode'] = ctc_validation_mode
        selected.update(mod_b.control_v2_override_arguments(mod_cfg))
        # Native include preserves intentional empty scalar overrides in Humble.
        source = ('from launch import LaunchDescription\n'
                  'from launch.actions import IncludeLaunchDescription\n'
                  'from launch.launch_description_sources import PythonLaunchDescriptionSource\n'
                  'def generate_launch_description():\n'
                  '    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(' +
                  repr(str(share('openarmx_bringup', 'launch/openarmx.control_v2.launch.py'))) +
                  '), launch_arguments=' + repr(selected) + '.items())])\n')
        with tempfile.NamedTemporaryFile(mode='w', prefix='openarmx_manager_', suffix='.launch.py', delete=False) as f:
            f.write(source)
            self.temporary.append(f.name)
        self.controllers.clear()
        self.parameter_values.clear()
        self.settings = values
        self.settings['modular_config'] = mod_cfg
        self.settings['ik_parameters'] = ik_parameters
        self.settings['ctc_validation_mode'] = ctc_validation_mode
        self.control_ik_started = False
        self._ctc_auto_started = False
        self.start_deadline = time.monotonic() + 95
        try:
            fake_arg = 'use_fake_hardware:=' + ros_text(bool(values['use_fake_hardware']))
            self.processes['control'].start(['ros2', 'launch', f.name, fake_arg])
        except Exception:
            self.start_deadline = 0.
            raise

    def start_moveit(self, values):
        if self.processes['ik'].running or full_name(self.namespace, 'vr_cartesian_rt_mapper') in self.nodes:
            raise RuntimeError('请先停止 VR 笛卡尔映射，再启动 MoveIt。')
        if time.monotonic() - self.last_graph > 3.5:
            raise RuntimeError('ROS 发现信息陈旧。')
        if self.processes['moveit'].running or full_name(self.namespace, 'move_group') in self.nodes:
            raise RuntimeError('当前命名空间已有 MoveIt。')
        if time.monotonic() - self.controllers_at > 3:
            raise RuntimeError('控制器状态陈旧，请等待重新发现活动控制器。')
        active = [n for n, state in self.controllers.items() if state == 'active']
        sides = self.settings.get('arm_selection', 'both')
        if sides != 'both':
            raise RuntimeError('本轮 MoveIt 只验收双臂；单臂规划组需要专项核验。')
        needed = [side for side in ('left', 'right') if any(
            n == side + '_joint_trajectory_controller' or n == side + '_torque_guard_jtc'
            for n in active) or (full_name(self.namespace, side + '_mit_trajectory_adapter') in self.nodes and
                any(side + '_' + suffix in active for suffix in ('forward_position_controller', 'forward_velocity_controller')))
            or (full_name(self.namespace, side + '_controller_mux') in self.nodes and (
                self.controllers.get(side + '_jtc_backend') in ('active', 'inactive') or
                self.controllers.get(side + '_torque_guard_jtc') in ('active', 'inactive') or
                full_name(self.namespace, side + '_mit_trajectory_adapter') in self.nodes))]
        actions = getattr(self, 'actions', [])
        if len(needed) != 2 or not all(any(n.startswith(full_name(self.namespace, side + '_')) and n.endswith('/follow_joint_trajectory')
                for n, types in actions) for side in ('left', 'right')):
            raise RuntimeError('双臂轨迹控制器/FollowJointTrajectory Action 未就绪；需要 Trajectory 控制栈。')
        xml = self.models.get('robot_description', '')
        if not xml:
            raise RuntimeError('当前控制栈模型未收到。')
        publishers = self.details.get('console_publishers', [])
        if publishers:
            raise RuntimeError('发现其他实时命令发布者，请先停止其他指令源：' + str(publishers))
        velocity = float(values.get('max_velocity', 1))
        accel = float(values.get('max_acceleration', 1))
        tolerance = float(values.get('allowed_start_tolerance', .02))
        import math
        if not all(math.isfinite(x) for x in (velocity, accel, tolerance)) or not (0 < velocity <= 1.5 and 0 < accel <= 2 and 0 < tolerance <= math.radians(5)):
            raise ValueError('MoveIt参数超出 launch 允许范围。')
        args = dict(namespace=self.namespace, launch_rviz=bool(values.get('launch_rviz', True)),
                    max_velocity=velocity, max_acceleration=accel, allowed_start_tolerance=tolerance)
        self.processes['moveit'].start(['ros2', 'launch', 'openarmx_bimanual_moveit_config', 'move_group_v2.launch.py'] +
            [k + ':=' + ros_text(v) for k, v in args.items() if v != ''])

    def result(self, result):
        job = self.jobs.pop(result['token'], None)
        if not job:
            return
        if job.get('event') == 'controllers':
            self.controllers = result.get('controllers', {}) if result['success'] else {}
            self.controllers_at = time.monotonic() if result['success'] else 0.
            if self.settings.get('expected_controllers'):
                expected = self.settings['expected_controllers']
                if all(self.controllers.get(name) == 'active' for name in expected):
                    self.start_deadline = 0.
                    emit('log', line='独立夹爪模块控制栈已就绪。')
            else:
                sides = ('left', 'right') if self.settings.get('arm_selection', 'both') == 'both' else (self.settings['arm_selection'],)
                mode, execution = self.settings.get('control_mode'), self.settings.get('execution')
                mod_cfg = self.settings.get('modular_config') or {}
                required = [
                    ('cartesian_controller',)
                    if execution == 'cartesian_rt'
                    else (
                        ('joint_trajectory_controller', 'torque_guard_jtc')
                        if (mod_cfg.get(f'{side}_control_mode') or mode) == 'csp' and execution in ('trajectory', 'cartesian')
                        else (self.settings.get('forward_controller_name', 'forward_position_controller'),)
                    )
                    for side in sides
                ]
                if self.controllers.get('joint_state_broadcaster') == 'active' and all(any(
                        self.controllers.get(side + '_' + suffix) == 'active' for suffix in suffixes) for side, suffixes in zip(sides, required)):
                    was_starting = bool(self.start_deadline)
                    self.start_deadline = 0.
                    if was_starting:
                        emit('log', line='控制栈已就绪。')
                    self._maybe_autostart_ctc()
        else:
            if result.get('success'):
                self.parameter_values.setdefault(job['target'], {}).update(result.get('values', {}))
            emit(job.pop('event'), **job, **{k: v for k, v in result.items() if k not in ('token', 'target')})

    def _maybe_autostart_ctc(self):
        """Auto-launch openarmx_cartesian_trajectory_adapter alongside pure trajectory control stack.

        Unified and cartesian execution modes already bundle CTC inside openarmx.control_v2.launch.py.
        """
        if self._ctc_auto_started or self.stop_all or self.quitting:
            return
        if not self.processes['control'].running or self.processes['ctc'].running:
            return
        if self.settings.get('expected_controllers'):
            return
        if self.settings.get('execution') != 'trajectory':
            return
        arm_sel = self.settings.get('arm_selection', 'both') or 'both'
        sides = ('left', 'right') if arm_sel == 'both' else (arm_sel,)
        mod_cfg = self.settings.get('modular_config') or {}
        default_mode = str(self.settings.get('control_mode', 'mit') or 'mit').lower()
        validation_mode = str(self.settings.get('ctc_validation_mode', 'strict') or 'strict')
        if validation_mode not in ('strict', 'best_effort'):
            validation_mode = 'strict'
        ns_arg = self.namespace.strip('/')
        prefix = (ns_arg + '/') if ns_arg else ''
        action_names = {
            str(entry[0]).lstrip('/')
            for entry in getattr(self, 'actions', [])
            if isinstance(entry, (list, tuple)) and entry
        }
        node_specs = []
        for side in sides:
            side_mode = str(mod_cfg.get(f'{side}_control_mode') or default_mode).lower()
            if side_mode not in ('mit', 'csp'):
                continue
            existing = (
                full_name(self.namespace, f'openarmx_cartesian_trajectory_{side}'),
                full_name(self.namespace, f'{side}_cartesian_trajectory_adapter'),
                full_name(self.namespace, f'{side}_cartesian_trajectory_action'),
            )
            if any(name in self.nodes for name in existing):
                continue
            guarded = f'{side}_torque_guard_jtc'
            std = f'{side}_joint_trajectory_controller'
            if (side_mode == 'csp'
                    and self.controllers.get(guarded) == 'active'
                    and (prefix + std + '/follow_joint_trajectory') not in action_names):
                ctrl_name = guarded
            else:
                ctrl_name = std
            node_specs.append((side, {
                'arm': side,
                'ik_backend': 'kdl',
                'execution_backend': side_mode,
                'joint_trajectory_controller_name': ctrl_name,
                'base_frame': 'openarmx_body_link0',
                'tool_frame': f'openarmx_{side}_link7_pico',
                'joint_state_topic': 'joint_states',
                'max_cartesian_speed': 0.1,
                'max_angular_speed': 0.5,
                'resample_dt': 0.02,
                'validation_mode': validation_mode,
            }))
        if not node_specs:
            self._ctc_auto_started = True
            return
        lines = [
            'from launch import LaunchDescription',
            'from launch_ros.actions import Node',
            'def generate_launch_description():',
            '    ns = ' + repr(ns_arg),
            '    return LaunchDescription([',
        ]
        for side, params in node_specs:
            lines.append(
                '        Node(package="openarmx_cartesian_trajectory_adapter", '
                'executable="cartesian_trajectory_node", '
                f'name="openarmx_cartesian_trajectory_{side}", namespace=ns, '
                'parameters=[' + repr(params) + '], output="screen"),'
            )
        lines.append('    ])')
        with tempfile.NamedTemporaryFile(mode='w', prefix='openarmx_auto_ctc_', suffix='.launch.py', delete=False) as f:
            f.write('\n'.join(lines) + '\n')
            self.temporary.append(f.name)
        self._ctc_auto_started = True
        try:
            self.processes['ctc'].start(['ros2', 'launch', f.name])
            emit('log', line='已随轨迹控制栈自动启动笛卡尔轨迹服务（CTC）。')
        except Exception as exc:
            self._ctc_auto_started = False
            emit('error', reason=f'自动启动笛卡尔轨迹服务（CTC）失败：{exc}')

    def _check_signal_shutdown(self):
        if not self._signal_shutdown:
            return
        self._signal_shutdown = False
        self.notifier.setEnabled(False)
        self.quitting = self.stop_all = True
        if any(p.running for p in self.processes.values()):
            self.stop()
        else:
            self.stop_all = False
            self.finish()

    def process_changed(self, key):
        process = self.processes[key]
        was_running = self._process_states[key]
        self._process_states[key] = process.running
        if was_running and not process.running:
            self.pipeline_deadlines.pop(key,None)
            if key == 'ik':
                self.pipeline_deadlines.pop('ik', None)
                if self.stop_receiver:
                    self.processes['bridge'].stop()
                    if not self.processes['bridge'].running:
                        self.stop_receiver = False
            if key == 'bridge':
                self.stop_receiver = False
            if key == 'control':
                self.processes['ik'].stop()
                if self.processes['ctc'].running:
                    self.processes['ctc'].stop()
        if key == 'control' and was_running and not process.running:
            self.start_deadline = 0.
            self._ctc_auto_started = False
            self.controllers = {}
            self.parameter_values.clear()
            if self.processes['moveit'].running:
                self.processes['moveit'].stop()
            if self.processes['ctc'].running:
                self.processes['ctc'].stop()
        should_finish = False
        if self.stop_all:
            if any(p.running for p in self.processes.values()):
                self.stop()
            else:
                self.stop_all = False
                should_finish = self.quitting
        stopping = (process.stopping or self.stop_all or (key == 'bridge' and self.stop_receiver)) and process.running
        emit('process', kind=key, running=process.running, stopping=stopping,
             busy=bool(self.start_deadline or self.pipeline_deadlines or self.stop_all or self.stop_receiver or any(p.stopping and p.running for p in self.processes.values())),
             exit_code=process.returncode, pid=process.proc.pid if process.proc is not None else None)
        if should_finish:
            self.finish()

    def stop(self):
        for key in ('ik', 'ctc', 'moveit', 'bridge', 'control'):
            if self.processes[key].running:
                self.processes[key].stop()
                return

    def tick(self):
        if self.stop_receiver and not self.processes['ik'].running:
            self.processes['bridge'].stop()
            if not self.processes['bridge'].running:
                self.stop_receiver = False
        manager = full_name(self.namespace, 'controller_manager')
        if manager in self.nodes and not any(j.get('event') == 'controllers' for j in self.jobs.values()):
            token = self.worker.submit('controllers', target=manager)
            self.jobs[token] = dict(event='controllers')
        for kind,deadline in list(self.pipeline_deadlines.items()):
            if time.monotonic()-self.last_graph<3.5 and self.pipeline_target(kind) in self.nodes:
                self.pipeline_deadlines.pop(kind,None)
            elif time.monotonic()>deadline:
                self.pipeline_deadlines.pop(kind,None)
                self.processes[kind].stop()
                emit('error',reason=kind+' 节点启动就绪超时，已停止自有进程。')
        if self.start_deadline and time.monotonic() > self.start_deadline:
            self.start_deadline = 0.
            emit('error', reason='启动就绪超时，正在停止本实例启动的栈。')
            self.stop_all = True
        if self.stop_all:
            if any(p.running for p in self.processes.values()):
                self.stop()
            else:
                self.stop_all = False
                if self.quitting:
                    self.finish()
        for key in self.processes:
            self.process_changed(key)

    def finish(self):
        self.timer.stop()
        self._signal_timer.stop()
        self.worker.requestInterruption()
        self.worker.wait(3000)
        if self.worker.isRunning():
            emit('error', reason='ROS 后台线程尚未退出，请稍后关闭。')
            return
        for path in self.temporary:
            Path(path).unlink(missing_ok=True)
        self.app.quit()


if __name__ == '__main__':
    app = QCoreApplication(sys.argv)
    try:
        # Let the parent GUI handle terminal Ctrl+C and coordinate shutdown;
        # if the GUI dies unexpectedly, stdin EOF or SIGTERM triggers full cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        backend = Backend(app, sys.argv[1] if len(sys.argv) > 1 else '')
        signal.signal(signal.SIGTERM, lambda *_: setattr(backend, '_signal_shutdown', True))
        sys.exit(app.exec_())
    except Exception as error:
        emit('error', reason=str(error))
        sys.exit(1)
