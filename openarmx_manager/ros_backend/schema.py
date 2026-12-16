"""Typed parameter catalogue and mode visibility, separate from Qt and ROS I/O."""
from dataclasses import dataclass, replace
import math
from pathlib import Path
import runpy

import yaml
from ament_index_python.packages import get_package_share_directory


@dataclass(frozen=True)
class Field:
    name: str
    label: str
    default: object
    group: str = '基本设置'
    choices: tuple = ()
    minimum: float = None
    maximum: float = None
    length: int = None
    hint: str = ''

    def parse(self, value):
        if self.default is None:
            return value
        kind = type(self.default)
        if kind is bool:
            if not isinstance(value, bool):
                raise ValueError(self.name + ' 必须为布尔值')
        elif kind is int:
            if isinstance(value, bool) or int(value) != float(value):
                raise ValueError(self.name + ' 必须为整数')
            value = int(value)
        elif kind is float:
            value = float(value)
        elif kind is list:
            if isinstance(value, str):
                value = yaml.safe_load(value)
            if not isinstance(value, (list, tuple)) or len(value) != self.length:
                raise ValueError(self.name + ' 需要 ' + str(self.length) + ' 个数值')
            if any(isinstance(x, bool) for x in value):
                raise ValueError(self.name + ' 数组必须为数值')
            value = [float(x) for x in value]
        else:
            value = str(value)
        numbers = value if kind is list else ([value] if kind in (int, float) else [])
        for number in numbers:
            if not math.isfinite(number):
                raise ValueError(self.name + ' 必须为有限数值')
            if self.minimum is not None and number < self.minimum:
                raise ValueError(self.name + ' 小于下限 ' + str(self.minimum))
            if self.maximum is not None and number > self.maximum:
                raise ValueError(self.name + ' 大于上限 ' + str(self.maximum))
        if self.choices and value not in self.choices:
            raise ValueError(self.name + ' 不在可选值中')
        return value


def share(package, relative):
    return Path(get_package_share_directory(package)) / relative


def control_start_fields():
    # Read installed launch declarations, not a second copy of its defaults.
    from launch.actions import DeclareLaunchArgument
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    module = runpy.run_path(str(share('openarmx_bringup', 'launch/openarmx.control_v2.launch.py')))
    defaults = {}
    for action in module['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            defaults[action.name] = perform_substitutions(LaunchContext(), action.default_value)
    labels = {
        'use_fake_hardware': '运行设备',
        'arm_selection': '启用手臂',
        'control_mode': '手臂电机模式', 'execution': '执行接口',
        'update_rate': '控制频率 / Hz', 'hand': '启用普通夹爪',
        'launch_rviz': '启动 RViz2', 'enable_forward_effort': '启用内部 RNEA',
        'feedforward_scale': '共用前馈系数（空：使用 YAML）',
        'left_feedforward_scale': '左臂前馈系数（空：继承）',
        'right_feedforward_scale': '右臂前馈系数（空：继承）',
        'max_velocity': 'FPC 速度上限 / rad/s（空：使用 YAML）',
        'max_acceleration': 'FPC 加速度上限 / rad/s²（空：使用 YAML）',
        'csp_speed_limit': 'CSP 电机限速 / rad/s（空：使用 speed_limit）',
        'speed_limit': 'Speed/CSP 回退电机限速 / rad/s',
        'speed_acceleration': 'Speed 电机加速度 / rad/s²',
        'speed_kout': '速度位置外环 Kout（空：使用 YAML）',
        'left_can_interface': '左臂 CAN', 'right_can_interface': '右臂 CAN',
        'config_file': '控制器覆盖 YAML（绝对路径）',
        'gripper_control': '夹爪命令接口', 'gripper_control_mode': '夹爪电机模式',
        'namespace': 'ROS 命名空间', 'can_fd': 'CAN FD',
        'description_package': '机器人模型包', 'description_file': '机器人模型 Xacro',
        'arm_type': '模型手臂类型', 'fake_sensor_commands': '假传感器命令',
        'trajectory_retime_enable': 'MIT 轨迹时间缩放',
        'forward_controller_name': 'Forward 控制器实例名称',
        'cartesian_solver': '笛卡尔实时求解核',
        'cartesian_response_mode': '笛卡尔响应模式',
        'cartesian_nonconverged_policy': '未收敛处理策略',
    }
    choices = {
        'use_fake_hardware': (True, False),
        'arm_selection': ('both', 'left', 'right'),
        'control_mode': ('mit', 'csp', 'speed'),
        'execution': ('unified', 'forward', 'trajectory', 'cartesian', 'cartesian_rt'),
        'cartesian_solver': ('qp', 'dls', 'fd'),
        'cartesian_response_mode': ('precision', 'fast'),
        'cartesian_nonconverged_policy': ('best_effort', 'hold_last', 'strict'),
        'gripper_control': ('auto', 'topic', 'action'),
        'gripper_control_mode': ('mit', 'csp'),
        'forward_controller_name': ('forward_position_controller', 'forward_velocity_controller'),
    }
    fields = []
    for key, value in defaults.items():
        if value in ('true', 'false'):
            value = value == 'true'
        if key == 'update_rate':
            value = int(value)
        group = '基本设置' if key in ('use_fake_hardware', 'control_mode', 'execution', 'cartesian_solver',
            'cartesian_response_mode', 'cartesian_nonconverged_policy', 'hand',
            'update_rate', 'max_velocity', 'max_acceleration', 'launch_rviz') else '高级启动设置'
        fields.append(Field(key, labels.get(key, key), value, group, choices.get(key, ())))
    # IK is an independent input pipeline.  It is intentionally not part of
    # the control-stack launch contract because trajectory and forward modes
    # do not start or validate an IK backend.  Keeping it out of this schema
    # also prevents a persisted IK-page choice (for example FD) from being
    # parsed as a control-stack argument during JTC startup.
    return fields


def bridge_fields():
    fields = [
        Field('listen_address', 'UDP 监听地址', '0.0.0.0'),
        Field('listen_port', 'UDP 端口', 5100, minimum=1, maximum=65535),
        Field('stamp_mode', '时间戳模式', 'receive', choices=('receive', 'source_ros'),
              hint='Pico 使用 receive；source_ros 仅供已经同步到主机 ROS 时钟的发送端'),
        Field('source_max_age_s', '来源最大年龄 / s', .25, minimum=.000001),
        Field('publish_tf', '发布 TF', False),
        Field('frame_id', 'Pose 父坐标框', 'pico_hmd'),
        Field('left_child_frame_id', '左手 TF 子框', 'pico_left_controller'),
        Field('right_child_frame_id', '右手 TF 子框', 'pico_right_controller'),
    ]
    topics = {
        'left_pose_topic': 'pico_left_controller/pose',
        'right_pose_topic': 'pico_right_controller/pose',
        'left_absolute_pose_topic': 'vr/left/pose_absolute',
        'right_absolute_pose_topic': 'vr/right/pose_absolute',
        'head_pose_topic': 'vr/head/pose', 'control_mode_topic': 'vr/control_mode',
        'calibrate_done_topic': 'vr/calibrate_done', 'absolute_rate_topic': 'vr/rate',
        'pose_source_mode_topic': 'vr/controller_pose_mode',
        'button_a_topic': 'pico_right_controller/button_a',
        'button_b_topic': 'pico_right_controller/button_b',
        'button_x_topic': 'pico_left_controller/button_x',
        'button_y_topic': 'pico_left_controller/button_y',
    }
    for side in ('left', 'right'):
        for suffix in ('trigger', 'grip', 'rate', 'joystick'):
            topics[side + '_' + suffix + '_topic'] = 'pico_' + side + '_controller/' + suffix
        topics[side + '_joystick_button_topic'] = 'pico_' + side + '_controller/button_joystick'
        for suffix in ('trigger', 'grip'):
            topics[side + '_absolute_' + suffix + '_topic'] = 'vr/' + side + '/' + suffix
    for button, side in (('a', 'right'), ('b', 'right'), ('x', 'left'), ('y', 'left')):
        topics['absolute_button_' + button + '_topic'] = 'vr/' + side + '/button_' + button
    fields += [Field(k, k, v, '话题映射（修改后须重启）') for k, v in topics.items()]
    return fields


IK_LABELS = {
    'algorithm_mode': 'IK 算法', 'output_format': '输出格式', 'control_rate': 'IK 频率 / Hz',
    'base_link': '基坐标框', 'left_tcp_link': '左臂 TCP', 'right_tcp_link': '右臂 TCP',
    'ik_damping': '求解阻尼', 'ik_iterations': 'precision 迭代次数',
    'fast_iterations': 'fast 迭代次数', 'ik_nonconverged_policy': '旧版不收敛策略',
    'nonconverged_policy': '未收敛处理策略', 'max_fallback_cycles': '最大回退周期数',
    'input_timeout_s': 'VR 输入超时 / s', 'joint_state_timeout_s': '关节反馈超时 / s',
    'grip_threshold': 'Grip 激活阈值', 'position_scale_xyz': 'XYZ 位移倍率',
    'body_anchor_offset': '身体锚点偏移 / m（绝对模式）',
    'velocity_limit_enable': '关节速度限制', 'acceleration_limit_enable': '关节加速度限制',
    'jerk_limit_enable': 'Jerk 限制', 'step_limit_enable': '关节步长门控',
    'max_velocity': 'J1–J7 速度上限 / rad/s',
    'max_acceleration': 'J1–J7 加速度上限 / rad/s²',
    'max_jerk': 'J1–J7 Jerk 上限 / rad/s³',
    'max_step_deg': '慢档相对实测位置上限 / 度', 'fast_max_step_deg': '快档相对实测位置上限 / 度',
    'step_limit_threshold_deg': '限步触发误差 / 度',
    'prediction_enable': '启用预测', 'prediction_lead_s': '预测提前 / s',
    'prediction_max_horizon_s': '预测上限 / s', 'velocity_estimation_mode': '速度估计（0差分 / 1OneEuro）',
    'velocity_cutoff_hz': '速度估计截止 / Hz', 'shaping_frequency': '整形自然频率 / rad/s',
    'shaping_damping': '整形阻尼比', 'soft_start_s': '软启动 / s',
    'gripper_enable': '输出夹爪命令', 'gripper_max_speed': '单指关节限速 / m/s',
    'gripper_smoothing_enable': '夹爪平滑及限速（关闭：直接跟随扳机）',
    'arm_selection': '启用手臂（与控制栈匹配，重启生效）',
    'gripper_cutoff_hz': '夹爪低通 / Hz', 'gripper_deadband': '夹爪死区 / m',
    'button_motion_enable': '启用 B回零 / Y抬臂快捷键',
    'button_motion_step_deg': '按键动作步长 / 度每周期',
    'button_motion_done_tolerance_deg': '按键完成容差 / 度',
    'button_motion_timeout_s': '按键动作超时 / s',
    'cartesian_velocity_limit_enable': '笛卡尔速度限制',
    'cartesian_step_limit_enable': '笛卡尔步长限制',
    'max_cartesian_linear_velocity': '末端线速度 / m/s',
    'max_cartesian_angular_velocity': '末端角速度 / rad/s',
    'max_cartesian_linear_step': '末端位置步长 / m每周期',
    'max_cartesian_angular_step': '末端旋转步长 / rad每周期',
    'max_position_residual': '位置残差门 / m', 'max_rotation_residual': '旋转残差门 / rad',
    'debug_trace_enable': '开启逐周期调试记录',
    'ik_warm_start_enable': '会话内 IK warm start',
}


_IK_PRECISION_DEFAULTS = {
    'algorithm_mode': 'precision',
    'output_format': 'joint_reference',
    'control_rate': 250.0,
    'base_link': 'openarmx_body_link0',
    'left_tcp_link': 'openarmx_left_link7_pico',
    'right_tcp_link': 'openarmx_right_link7_pico',
    'ik_damping': 0.02,
    'ik_iterations': 6,
    'fast_iterations': 1,
    'nonconverged_policy': 'best_effort',
    'max_fallback_cycles': 8,
    'input_timeout_s': 0.10,
    'joint_state_timeout_s': 0.05,
    'grip_threshold': 0.50,
    'position_scale_xyz': [1.0, 1.0, 1.0],
    'body_anchor_offset': [0.0, 0.0, 0.0],
    'velocity_limit_enable': True,
    'acceleration_limit_enable': False,
    'jerk_limit_enable': False,
    'step_limit_enable': False,
    'max_velocity': [2.5, 2.5, 3.0, 3.0, 3.5, 3.5, 3.5],
    'max_acceleration': [10.0, 10.0, 12.0, 12.0, 14.0, 14.0, 14.0],
    'max_jerk': [50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0],
    'max_step_deg': [4.0, 4.0, 4.0, 4.0, 4.0, 4.0, 4.0],
    'fast_max_step_deg': [8.0, 8.0, 8.0, 8.0, 8.0, 8.0, 8.0],
    'step_limit_threshold_deg': [20.0, 16.0, 12.0, 12.0, 14.0, 8.0, 12.0],
    'prediction_enable': False,
    'prediction_lead_s': 0.012,
    'prediction_max_horizon_s': 0.03,
    'velocity_estimation_mode': 0,
    'velocity_cutoff_hz': 6.0,
    'shaping_frequency': 8.0,
    'shaping_damping': 1.0,
    'soft_start_s': 0.30,
    'gripper_enable': True,
    'gripper_smoothing_enable': False,
    'gripper_max_speed': 0.08,
    'gripper_cutoff_hz': 12.0,
    'gripper_deadband': 0.0005,
    'button_motion_enable': True,
    'button_motion_step_deg': 0.5,
    'button_motion_done_tolerance_deg': 1.0,
    'button_motion_timeout_s': 10.0,
    'cartesian_velocity_limit_enable': False,
    'cartesian_step_limit_enable': False,
    'max_cartesian_linear_velocity': 0.5,
    'max_cartesian_angular_velocity': 1.5,
    'max_cartesian_linear_step': 0.01,
    'max_cartesian_angular_step': 0.05,
    'max_position_residual': 0.015,
    'max_rotation_residual': 0.08,
    'debug_trace_enable': False,
    'ik_warm_start_enable': True,
}


def ik_fields(mode='precision'):
    values = dict(_IK_PRECISION_DEFAULTS)
    if mode == 'fast':
        values['algorithm_mode'] = 'fast'
        values['output_format'] = 'legacy_position'
    for side in ('left', 'right'):
        for suffix in ('axis_matrix', 'orientation_matrix'):
            values.setdefault(side + '_' + suffix, [1., 0., 0., 0., 1., 0., 0., 0., 1.])
        values.setdefault(side + '_absolute_axis_matrix', [0., 0., -1., -1., 0., 0., 0., 1., 0.])
    values.setdefault('button_motion_enable', True)
    values.setdefault('gripper_smoothing_enable', False)
    values.setdefault('button_motion_step_deg', .5)
    values.setdefault('button_motion_done_tolerance_deg', 1.)
    values.setdefault('button_motion_timeout_s', 10.)
    values.setdefault('nonconverged_policy', 'best_effort')
    values.setdefault('max_fallback_cycles', 8)
    choices = {'algorithm_mode': ('fast', 'precision'),
               'arm_selection': ('both', 'left', 'right'),
               'output_format': ('legacy_position', 'joint_reference'),
               'velocity_estimation_mode': (0, 1),
               'nonconverged_policy': ('best_effort', 'hold_last', 'strict')}
    fields = []
    for key, val in values.items():
        if key in ('robot_description', 'arm_selection', 'ik_nonconverged_policy'):
            continue
        group = '算法与坐标框'
        if key.startswith(('prediction', 'one_euro', 'velocity_cutoff', 'velocity_estimation', 'soft_start', 'shaping')):
            group = '预测、滤波与整形'
        elif key in ('velocity_limit_enable', 'acceleration_limit_enable', 'jerk_limit_enable', 'step_limit_enable') or key.startswith(('max_', 'cartesian_', 'step_limit_threshold')):
            group = '限幅与接受门'
        elif key.startswith(('gripper', 'button_motion')):
            group = '夹爪与按键'
        elif key.endswith('_matrix') or key in ('body_anchor_offset', 'position_scale_xyz'):
            group = '坐标映射（高级）'
        if key in ('step_limit_enable', 'max_step_deg', 'fast_max_step_deg', 'step_limit_threshold_deg'):
            group = '关节步长门控（fast / precision 共用）'
        if key in ('nonconverged_policy', 'max_fallback_cycles'):
            group = '故障回退'
        if isinstance(val, list):
            val = [float(x) for x in val]
        f = Field(key, IK_LABELS.get(key, key), val, group, choices.get(key, ()),
                  length=len(val) if isinstance(val, list) else None)
        if key == 'nonconverged_policy':
            f = replace(f, hint=('best_effort 接受有限近似解，hold_last 保留此前已接受目标，'
                                 'strict 未收敛时立即停止。fast 模式始终优先连续响应。'))
        if key == 'max_fallback_cycles':
            f = replace(f, minimum=1, maximum=1000,
                        hint='连续未收敛超过此周期数后停止输出。')
        if group.startswith('关节步长门控'):
            f = replace(f, hint='IK 解与实测关节位置之差超过触发阈值时，才裁剪为实测位置 ± 所选档位上限；不是无条件限制每周期指令增量。两种算法均适用。')
        if key == 'control_rate':
            f = replace(f, minimum=60, maximum=250)
        if key in ('left_tcp_link', 'right_tcp_link'):
            side = key.split('_')[0]
            f = replace(f, choices=tuple('openarmx_' + side + '_' + x for x in
                         ('link7_pico', 'gripper_back_center', 'gripper_front_center')))
        fields.append(f)
    return fields


def qp_ik_fields():
    """Parameter catalogue for the independent openarmx_qp_ik backend."""
    values = {
        'control_rate': 250.0,
        'base_link': 'openarmx_body_link0',
        'left_tcp_link': 'openarmx_left_link7_pico',
        'right_tcp_link': 'openarmx_right_link7_pico',
        'input_timeout_s': 0.10,
        'joint_state_timeout_s': 0.05,
        'grip_threshold': 0.50,
        'validity_timeout_s': 0.10,
        'input_velocity_cutoff_hz': 6.0,
        'soft_start_s': 0.30,
        'output_shaping_enable': True,
        'shaping_frequency': 8.0,
        'shaping_damping': 1.0,
        'position_scale_xyz': [1.0, 1.0, 1.0],
        'velocity_limit_enable': True,
        'max_velocity': [2.5, 2.5, 3.0, 3.0, 3.5, 3.5, 3.5],
        'acceleration_limit_enable': True,
        'max_acceleration': [10.0, 10.0, 12.0, 12.0, 14.0, 14.0, 14.0],
        'jerk_limit_enable': False,
        'max_jerk': [50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0],
        'step_limit_enable': False,
        'max_step_deg': [4.0, 4.0, 4.0, 4.0, 4.0, 4.0, 4.0],
        'step_limit_threshold_deg': [20.0, 16.0, 12.0, 12.0, 14.0, 8.0, 12.0],
        'joint_position_margin': 0.02,
        'task_position_weight': 1.0,
        'task_rotation_weight': 0.35,
        'position_feedback_gain': 8.0,
        'rotation_feedback_gain': 6.0,
        'smooth_weight': 0.08,
        'solver_damping': 0.001,
        'solver_step': 0.8,
        'solver_tolerance': 1e-4,
        'solver_max_iterations': 40,
        'fallback_decay': 0.85,
        'max_fallback_cycles': 8,
        'solver_nonconverged_policy': 'best_effort',
        'max_position_residual': 0.015,
        'max_rotation_residual': 0.08,
        'gripper_enable': True,
    }
    labels = {
        'control_rate': 'QP 频率 / Hz',
        'base_link': '基坐标框', 'left_tcp_link': '左臂 TCP', 'right_tcp_link': '右臂 TCP',
        'input_timeout_s': 'VR 输入超时 / s', 'joint_state_timeout_s': '关节反馈超时 / s',
        'grip_threshold': 'Grip 激活阈值', 'validity_timeout_s': '参考有效期 / s',
        'input_velocity_cutoff_hz': '输入速度截止频率 / Hz', 'soft_start_s': '软启动 / s',
        'output_shaping_enable': '启用输出整形', 'shaping_frequency': '整形自然频率 / rad/s',
        'shaping_damping': '整形阻尼比',
        'position_scale_xyz': 'XYZ 位移倍率',
        'velocity_limit_enable': '启用关节速度限制', 'max_velocity': 'J1–J7 速度上限 / rad/s',
        'acceleration_limit_enable': '启用关节加速度限制', 'max_acceleration': 'J1–J7 加速度上限 / rad/s²',
        'jerk_limit_enable': '启用关节 jerk 限制', 'max_jerk': 'J1–J7 jerk 上限 / rad/s³',
        'step_limit_enable': '启用关节步长限制', 'max_step_deg': 'J1–J7 最大步长 / deg',
        'step_limit_threshold_deg': '步长限制触发阈值 / deg',
        'joint_position_margin': '关节位置安全余量 / rad',
        'task_position_weight': '末端位置权重', 'task_rotation_weight': '末端姿态权重',
        'position_feedback_gain': '位置闭环反馈增益', 'rotation_feedback_gain': '姿态闭环反馈增益',
        'smooth_weight': '速度平滑权重', 'solver_damping': '求解阻尼',
        'solver_step': '投影梯度步长', 'solver_tolerance': '求解容差',
        'solver_max_iterations': '最大求解迭代次数', 'fallback_decay': '回退速度衰减',
        'max_fallback_cycles': '最大回退周期数',
        'solver_nonconverged_policy': '未收敛处理策略',
        'max_position_residual': '位置残差门 / m',
        'max_rotation_residual': '旋转残差门 / rad',
        'gripper_enable': '输出夹爪命令',
    }
    groups = {
        'control_rate': '基本设置', 'base_link': '算法与坐标框',
        'left_tcp_link': '算法与坐标框', 'right_tcp_link': '算法与坐标框',
        'input_timeout_s': '输入与反馈超时', 'joint_state_timeout_s': '输入与反馈超时',
        'grip_threshold': '输入与反馈超时', 'validity_timeout_s': '输入与反馈超时',
        'input_velocity_cutoff_hz': '输入速度与启动平滑', 'soft_start_s': '输入速度与启动平滑',
        'output_shaping_enable': '输出整形', 'shaping_frequency': '输出整形',
        'shaping_damping': '输出整形',
        'position_scale_xyz': '坐标映射',
        'velocity_limit_enable': '限幅与接受门', 'max_velocity': '限幅与接受门',
        'acceleration_limit_enable': '限幅与接受门', 'max_acceleration': '限幅与接受门',
        'jerk_limit_enable': '限幅与接受门', 'max_jerk': '限幅与接受门',
        'step_limit_enable': '限幅与接受门', 'max_step_deg': '限幅与接受门',
        'step_limit_threshold_deg': '限幅与接受门',
        'joint_position_margin': '限幅与接受门',
        'task_position_weight': 'QP 权重与求解器', 'task_rotation_weight': 'QP 权重与求解器',
        'position_feedback_gain': 'QP 权重与求解器', 'rotation_feedback_gain': 'QP 权重与求解器',
        'smooth_weight': 'QP 权重与求解器', 'solver_damping': 'QP 权重与求解器',
        'solver_step': 'QP 权重与求解器', 'solver_tolerance': 'QP 权重与求解器',
        'solver_max_iterations': 'QP 权重与求解器',
        'fallback_decay': '故障回退', 'max_fallback_cycles': '故障回退',
        'solver_nonconverged_policy': '故障回退',
        'max_position_residual': '故障回退', 'max_rotation_residual': '故障回退',
        'gripper_enable': '夹爪',
    }
    choices = {
        'left_tcp_link': tuple('openarmx_left_' + x for x in ('link7_pico', 'gripper_back_center', 'gripper_front_center')),
        'right_tcp_link': tuple('openarmx_right_' + x for x in ('link7_pico', 'gripper_back_center', 'gripper_front_center')),
        'solver_nonconverged_policy': ('best_effort', 'hold_last', 'strict'),
    }
    fields = []
    for key, value in values.items():
        if isinstance(value, list):
            value = [float(x) for x in value]
        minimum = None
        maximum = None
        if key == 'control_rate':
            minimum, maximum = 60.0, 250.0
        elif key in ('input_timeout_s', 'joint_state_timeout_s', 'validity_timeout_s'):
            minimum = 1e-4
        elif key in ('grip_threshold', 'solver_damping', 'solver_tolerance'):
            minimum = 0.0
        elif key in ('solver_step', 'fallback_decay'):
            minimum = 1e-6
            maximum = 1.0 if key == 'fallback_decay' else None
        elif key in ('solver_max_iterations', 'max_fallback_cycles'):
            minimum = 1
        elif key.endswith('_weight') or key.endswith('_feedback_gain'):
            minimum = 0.0
        elif key in ('max_velocity', 'max_acceleration', 'max_position_residual', 'max_rotation_residual'):
            minimum = 1e-6
        elif key == 'joint_position_margin':
            minimum = 0.0
        hint = ''
        if key == 'acceleration_limit_enable':
            hint = '第一轮 A/B 测试建议关闭，使 QP 与现有 precision IK 的默认限制保持一致。'
        if key == 'output_shaping_enable':
            hint = '默认开启，与 DLS precision 的默认输出行为保持一致。'
        if key == 'solver_nonconverged_policy':
            hint = 'best_effort 接受有限近似解继续运动。hold_last 拒绝当前新解并继续执行此前接受的目标。strict 未收敛或结果无效时立即停止并保持当前位置。'
        if key == 'joint_position_margin':
            hint = 'URDF 正负关节位置限位的安全余量。真机测试建议保留。'
        fields.append(Field(key, labels[key], value, groups[key], choices.get(key, ()),
                            minimum=minimum, maximum=maximum,
                            length=len(value) if isinstance(value, list) else None, hint=hint))
    return fields


def fd_ik_fields():
    """Parameter catalogue for the independent openarmx_fd_ik backend."""
    values = {
        'control_rate': 250.0,
        'base_link': 'openarmx_body_link0',
        'left_tcp_link': 'openarmx_left_link7_pico',
        'right_tcp_link': 'openarmx_right_link7_pico',
        'input_timeout_s': 0.10,
        'joint_state_timeout_s': 0.05,
        'grip_threshold': 0.50,
        'validity_timeout_s': 0.10,
        'error_scale': 1.0,
        'trans_p_gain': 160.0,
        'rot_p_gain': 120.0,
        'virtual_link_mass': 0.1,
        'velocity_damping': 0.96,
        'velocity_tracking_gain': 12.0,
        'velocity_damping_regularization': 0.02,
        'nonconverged_policy': 'best_effort',
        'max_fallback_cycles': 8,
        'max_position_residual': 0.015,
        'max_rotation_residual': 0.08,
        'position_limit_enable': True,
        'velocity_limit_enable': True,
        'acceleration_limit_enable': True,
        'jerk_limit_enable': False,
        'gripper_enable': False,
        'max_velocity': [2.5, 2.5, 3.0, 3.0, 3.5, 3.5, 3.5],
        'acceleration_velocity_ratio': 4.0,
        'max_acceleration': [10.0, 10.0, 12.0, 12.0, 14.0, 14.0, 14.0],
        'jerk_acceleration_ratio': 10.0,
        'max_jerk': [100.0, 100.0, 120.0, 120.0, 140.0, 140.0, 140.0],
        'position_scale_xyz': [1.0, 1.0, 1.0],
    }
    labels = {
        'control_rate': 'FD 频率 / Hz',
        'base_link': '基坐标框', 'left_tcp_link': '左臂 TCP', 'right_tcp_link': '右臂 TCP',
        'input_timeout_s': 'VR 输入超时 / s', 'joint_state_timeout_s': '关节反馈超时 / s',
        'grip_threshold': 'Grip 激活阈值', 'validity_timeout_s': '参考有效期 / s',
        'error_scale': 'Cartesian 误差缩放', 'trans_p_gain': '平移 P 增益',
        'rot_p_gain': '旋转 P 增益', 'virtual_link_mass': '虚拟连杆质量 / kg',
        'velocity_damping': '速度阻尼',
        'velocity_tracking_gain': '速度前馈跟踪增益',
        'velocity_damping_regularization': '速度前馈阻尼正则',
        'position_limit_enable': '启用关节位置限制',
        'gripper_enable': '输出夹爪命令',
        'nonconverged_policy': '未收敛处理策略', 'max_fallback_cycles': '最大回退周期数',
        'max_position_residual': '位置残差门 / m', 'max_rotation_residual': '旋转残差门 / rad',
        'velocity_limit_enable': '启用关节速度限制',
        'acceleration_limit_enable': '启用关节加速度限制',
        'jerk_limit_enable': '启用关节 jerk 限制',
        'max_velocity': 'J1–J7 速度上限 / rad/s',
        'acceleration_velocity_ratio': '加速度/速度倍率',
        'max_acceleration': 'J1–J7 加速度上限 / rad/s²',
        'jerk_acceleration_ratio': 'jerk/加速度倍率',
        'max_jerk': 'J1–J7 jerk 上限 / rad/s³',
        'position_scale_xyz': 'XYZ 位移倍率',
    }
    groups = {
        'control_rate': '基本设置',
        'base_link': '算法与坐标框', 'left_tcp_link': '算法与坐标框',
        'right_tcp_link': '算法与坐标框', 'position_scale_xyz': '算法与坐标框',
        'input_timeout_s': '输入与反馈超时', 'joint_state_timeout_s': '输入与反馈超时',
        'grip_threshold': '输入与反馈超时', 'validity_timeout_s': '输入与反馈超时',
        'error_scale': 'FD-IK 参数', 'trans_p_gain': 'FD-IK 参数',
        'rot_p_gain': 'FD-IK 参数', 'virtual_link_mass': 'FD-IK 参数',
        'velocity_damping': 'FD-IK 参数',
        'velocity_tracking_gain': 'FD-IK 参数',
        'velocity_damping_regularization': 'FD-IK 参数',
        'gripper_enable': '夹爪',
        'position_limit_enable': '限幅开关', 'velocity_limit_enable': '限幅开关',
        'acceleration_limit_enable': '限幅开关', 'jerk_limit_enable': '限幅开关',
        'max_velocity': '限幅参数', 'acceleration_velocity_ratio': '限幅参数',
        'max_acceleration': '限幅参数', 'jerk_acceleration_ratio': '限幅参数',
        'max_jerk': '限幅参数',
        'nonconverged_policy': '故障回退', 'max_fallback_cycles': '故障回退',
        'max_position_residual': '故障回退', 'max_rotation_residual': '故障回退',
    }
    choices = {
        'left_tcp_link': tuple('openarmx_left_' + x for x in
                               ('link7_pico', 'gripper_back_center', 'gripper_front_center')),
        'right_tcp_link': tuple('openarmx_right_' + x for x in
                                ('link7_pico', 'gripper_back_center', 'gripper_front_center')),
        'nonconverged_policy': ('best_effort', 'hold_last', 'strict'),
    }
    fields = []
    for key, value in values.items():
        minimum = None
        maximum = None
        if key == 'control_rate':
            minimum, maximum = 60.0, 250.0
        elif key in ('input_timeout_s', 'joint_state_timeout_s', 'validity_timeout_s'):
            minimum = 1e-4
        elif key in ('grip_threshold', 'virtual_link_mass', 'velocity_tracking_gain'):
            minimum = 0.0
        elif key in ('error_scale', 'trans_p_gain', 'rot_p_gain', 'velocity_damping',
                     'velocity_damping_regularization',
                     'acceleration_velocity_ratio', 'jerk_acceleration_ratio'):
            minimum = 1e-6
        elif key in ('max_velocity', 'max_acceleration', 'max_jerk',
                     'max_position_residual', 'max_rotation_residual'):
            minimum = 1e-6
        elif key == 'max_fallback_cycles':
            minimum, maximum = 1, 1000
        if isinstance(value, list):
            value = [float(x) for x in value]
        hint = ''
        if key == 'nonconverged_policy':
            hint = ('best_effort 接受有限结果继续运行。hold_last 保留此前已接受目标并短暂保持。'
                    'strict 未收敛时立即停止并保持当前位置。')
        if key == 'max_fallback_cycles':
            hint = '连续故障超过此周期数后，FD 自动发布 inactive。'
        fields.append(Field(key, labels[key], value, groups[key], choices.get(key, ()),
                            minimum=minimum, maximum=maximum,
                            length=len(value) if isinstance(value, list) else None,
                            hint=hint))
    return fields


def vr_mapper_fields():
    """Parameter catalogue for the lightweight vr_cartesian_rt_mapper node."""
    return [
        Field('control_rate', '映射频率 / Hz', 250.0, '基本设置', minimum=30.0, maximum=250.0),
        Field('base_frame', '基坐标框', 'openarmx_body_link0', '坐标与缩放'),
        Field('position_scale_xyz', 'XYZ 位移倍率', [1.0, 1.0, 1.0], '坐标与缩放', minimum=1e-3, length=3),
        Field('input_timeout_s', 'VR 输入超时 / s', 0.20, '输入与离合', minimum=0.01, maximum=2.0),
        Field('grip_threshold', 'Grip 激活阈值', 0.5, '输入与离合', minimum=0.0, maximum=1.0),
        Field('gripper_enable', '独立转发夹爪 Trigger', True, '夹爪'),
        Field('gripper_open_m', '夹爪张开行程 / m', 0.0, '夹爪', minimum=0.0, maximum=0.1),
        Field('gripper_close_m', '夹爪闭合行程 / m', 0.04, '夹爪', minimum=0.0, maximum=0.1),
    ]


def fpc_fields():
    values = yaml.safe_load(share('openarmx_bringup', 'config/controllers/openarmx_control_v2.yaml').read_text())
    values = values['left_forward_position_controller']['ros__parameters']
    keys = ['velocity_limit_enable', 'max_velocity', 'acceleration_limit_enable', 'max_acceleration',
            'rnea_enable', 'feedforward_scale', 'gravity',
            'feedforward_effort_limit_enable', 'feedforward_effort_limit',
            'feedforward_slew_rate_enable', 'feedforward_slew_rate',
            'command_timeout_s', 'speed_kout']
    keys += [x + '_joint' + str(i) for i in range(1, 8) for x in ('kp', 'kd')]
    labels = dict(IK_LABELS, rnea_enable='启用内部 RNEA', feedforward_scale='RNEA 补偿系数',
                  feedforward_effort_limit_enable='内部前馈扭矩幅值限制',
                  feedforward_effort_limit='J1–J7 内部前馈上限 / Nm',
                  feedforward_slew_rate_enable='内部前馈扭矩变化率限制',
                  feedforward_slew_rate='J1–J7 内部前馈变化率 / Nm/s',
                  gravity='重力向量 / m/s²', command_timeout_s='命令超时 / s', speed_kout='速度位置外环 Kout')
    fields = []
    for key in keys:
        val = values.get(key, 5. if key == 'speed_kout' else None)
        if isinstance(val, list):
            val = [float(x) for x in val]
        group = '限幅与超时'
        if key in ('rnea_enable', 'feedforward_scale', 'gravity'):
            group = 'MIT 前馈'
        if key.startswith(('feedforward_effort_', 'feedforward_slew_')):
            group = 'MIT 内部前馈限幅与变化率'
        if key.startswith(('kp_', 'kd_')):
            group = 'MIT 逐关节增益'
        hint = ''
        if key.startswith(('feedforward_effort_', 'feedforward_slew_')):
            hint = '仅作用内部 RNEA 路径，MIT full 外部扭矩旁路此处理；最终 max_effort 仍保留。变化率按每周期 rate × dt 限制，不是关节位置步长。'
        fields.append(Field(key, labels.get(key, key), val, group,
                            length=len(val) if isinstance(val, list) else None, hint=hint))
    return fields


DLS_FAST_RESPONSE_OVERRIDES = {
    'algorithm_mode': 'precision',
    'output_format': 'joint_reference',
    'velocity_limit_enable': True,
    'acceleration_limit_enable': False,
    'jerk_limit_enable': False,
    'max_velocity': [4.5, 4.5, 6.0, 6.0, 9.9, 9.9, 9.9],
    'shaping_frequency': 26.0,
    'shaping_damping': 0.90,
    'soft_start_s': 0.05,
    'velocity_cutoff_hz': 16.0,
    'prediction_lead_s': 0.018,
    'ik_iterations': 10,
}

QP_FAST_RESPONSE_OVERRIDES = {
    'velocity_limit_enable': True,
    'acceleration_limit_enable': False,
    'jerk_limit_enable': False,
    'max_velocity': [4.5, 4.5, 6.0, 6.0, 9.9, 9.9, 9.9],
    'shaping_frequency': 26.0,
    'shaping_damping': 0.90,
    'soft_start_s': 0.05,
    'input_velocity_cutoff_hz': 18.0,
    'position_feedback_gain': 18.0,
    'rotation_feedback_gain': 15.0,
    'smooth_weight': 0.02,
}


def defaults(fields):
    return {f.name: (list(f.default) if isinstance(f.default, list) else f.default) for f in fields}


def ik_response_presets():
    """Return precision (unchanged defaults) and fast parameter presets for DLS and QP."""
    dls_precision = defaults(ik_fields('precision'))
    dls_fast = dict(dls_precision)
    for key, value in DLS_FAST_RESPONSE_OVERRIDES.items():
        if key in dls_fast:
            dls_fast[key] = list(value) if isinstance(value, list) else value
    qp_precision = defaults(qp_ik_fields())
    qp_fast = dict(qp_precision)
    for key, value in QP_FAST_RESPONSE_OVERRIDES.items():
        if key in qp_fast:
            qp_fast[key] = list(value) if isinstance(value, list) else value
    return {
        'dls': {'precision': dls_precision, 'fast': dls_fast},
        'openarmx_qp_ik': {'precision': qp_precision, 'fast': qp_fast},
    }


def relevant(kind, name, values):
    """Use selected/actual mode plus enable switches to hide unrelated controls."""
    mode = values.get('control_mode', 'mit')
    if kind == 'control_start':
        if name == 'ik_backend':
            return False
        if name in ('cartesian_solver', 'cartesian_response_mode', 'cartesian_nonconverged_policy'):
            return values.get('execution') in ('unified', 'cartesian_rt')
        if name in ('enable_forward_effort', 'feedforward_scale', 'left_feedforward_scale',
                    'right_feedforward_scale'):
            if name.startswith(('left_', 'right_')) and values.get('arm_selection', 'both') not in ('both', name.split('_')[0]):
                return False
            return mode == 'mit'
        if name == 'trajectory_retime_enable':
            return mode == 'mit' and values.get('execution') == 'trajectory'
        if name == 'csp_speed_limit':
            return mode == 'csp'
        if name in ('speed_acceleration', 'speed_kout', 'forward_controller_name'):
            return mode == 'speed'
        if name == 'speed_limit':
            return mode in ('csp', 'speed')
        if name in ('left_can_interface', 'right_can_interface', 'can_fd'):
            if name.startswith(('left_', 'right_')) and values.get('arm_selection', 'both') not in ('both', name.split('_')[0]):
                return False
            return not values.get('use_fake_hardware', True)
        if name == 'fake_sensor_commands':
            return values.get('use_fake_hardware', True)
        if name in ('gripper_control_mode', 'gripper_control'):
            return values.get('hand', True)
        return name != 'namespace'  # Shared namespace lives in the main toolbar.
    if kind == 'fpc':
        if name.startswith(('kp_', 'kd_')) or name == 'rnea_enable':
            return mode == 'mit'
        if name in ('feedforward_scale', 'gravity'):
            return mode == 'mit' and values.get('rnea_enable', True)
        if name.startswith(('feedforward_effort_', 'feedforward_slew_')):
            if mode != 'mit' or not values.get('rnea_enable', True):
                return False
            gate = {'feedforward_effort_limit': 'feedforward_effort_limit_enable',
                    'feedforward_slew_rate': 'feedforward_slew_rate_enable'}
            return values.get(gate[name], True) if name in gate else True
        if name == 'speed_kout':
            return mode == 'speed' and values.get('velocity_law') == 'reference_plus_position_error'
        if name in ('acceleration_limit_enable', 'max_acceleration'):
            if mode != 'mit':
                return False
        if name == 'max_velocity':
            return values.get('velocity_limit_enable', True)
        if name == 'max_acceleration':
            return values.get('acceleration_limit_enable', False)
        if name in ('feedforward_scale', 'gravity'):
            return values.get('rnea_enable', True)
        return True
    if kind == 'bridge':
        if name == 'source_max_age_s':
            return values.get('stamp_mode') == 'source_ros'
        if name in ('left_child_frame_id', 'right_child_frame_id'):
            return values.get('publish_tf', False)
        return True
    if kind == 'ik':
        fast = values.get('algorithm_mode') == 'fast'
        if name.startswith('button_motion') or name == 'fast_iterations':
            return fast
        precision = (name.startswith(('prediction', 'one_euro', 'shaping', 'cartesian_', 'max_cartesian_'))
                     or name in ('ik_damping', 'ik_iterations', 'ik_nonconverged_policy',
                       'nonconverged_policy', 'max_fallback_cycles',
                       'max_position_residual', 'max_rotation_residual', 'velocity_estimation_mode',
                       'velocity_cutoff_hz', 'soft_start_s', 'velocity_limit_enable',
                       'acceleration_limit_enable', 'jerk_limit_enable', 'max_velocity',
                       'max_acceleration', 'max_jerk'))
        if fast and precision:
            return False
        if name.startswith('one_euro'):
            return values.get('velocity_estimation_mode', 0) == 1
        gate = {'max_velocity': 'velocity_limit_enable', 'max_acceleration': 'acceleration_limit_enable',
                'max_jerk': 'jerk_limit_enable', 'max_step_deg': 'step_limit_enable',
                'fast_max_step_deg': 'step_limit_enable', 'step_limit_threshold_deg': 'step_limit_enable',
                'prediction_lead_s': 'prediction_enable', 'prediction_max_horizon_s': 'prediction_enable',
                'max_cartesian_linear_velocity': 'cartesian_velocity_limit_enable',
                'max_cartesian_angular_velocity': 'cartesian_velocity_limit_enable',
                'max_cartesian_linear_step': 'cartesian_step_limit_enable',
                'max_cartesian_angular_step': 'cartesian_step_limit_enable',
                'button_motion_step_deg': 'button_motion_enable',
                'button_motion_done_tolerance_deg': 'button_motion_enable',
                'button_motion_timeout_s': 'button_motion_enable',
                'gripper_smoothing_enable': 'gripper_enable'}
        if name in ('gripper_cutoff_hz', 'gripper_deadband', 'gripper_max_speed'):
            return values.get('gripper_enable', True) and values.get('gripper_smoothing_enable', False)
        if name in gate:
            return values.get(gate[name], True)
    return True


def validate_launch(kind, values):
    if kind == 'control':
        if values.get('arm_selection', 'both') not in ('both', 'left', 'right'):
            raise ValueError('arm_selection 必须为 both/left/right')
        sel = values.get('arm_selection', 'both')
        sides = ('left', 'right') if sel == 'both' else (sel,)
        side_modes = {
            s: (str(values.get(f'{s}_control_mode', '') or '').strip().lower() or values.get('control_mode'))
            for s in sides
        }
        if any(m == 'speed' for m in side_modes.values()) and values.get('execution') in ('trajectory', 'cartesian'):
            raise ValueError('Speed 只支持 unified、forward 或 cartesian_rt 实时接口')
        if values.get('execution') == 'cartesian' and any(m != 'csp' for m in side_modes.values()):
            raise ValueError('Cartesian 轨迹执行目前要求 CSP 控制模式')
        guard_raw = values.get('torque_guard_enable', False)
        guard_on = (guard_raw.strip().lower() in ('true', '1', 'yes', 'on')) if isinstance(guard_raw, str) else bool(guard_raw)
        if values.get('execution') == 'cartesian' and guard_on:
            raise ValueError('Cartesian 轨迹执行暂不支持 torque_guard_enable:=true；请改用 trajectory 或 unified')
        if values.get('execution') in ('unified', 'cartesian_rt') and values.get('cartesian_solver', 'qp') not in ('qp', 'dls', 'fd'):
            raise ValueError('cartesian_solver 必须为 qp、dls 或 fd')
        if values.get('execution') in ('unified', 'cartesian_rt') and values.get('cartesian_response_mode', 'precision') not in ('precision', 'fast'):
            raise ValueError('cartesian_response_mode 必须为 precision 或 fast')
        if values.get('execution') in ('unified', 'cartesian_rt') and values.get('cartesian_nonconverged_policy', 'best_effort') not in ('best_effort', 'hold_last', 'strict'):
            raise ValueError('cartesian_nonconverged_policy 必须为 best_effort、hold_last 或 strict')
        if values.get('forward_controller_name') == 'forward_velocity_controller' and values.get('control_mode') != 'speed':
            raise ValueError('forward_velocity_controller 只用于 Speed')
        for name, upper in (('max_velocity', 1.5), ('max_acceleration', 2.0)):
            if str(values.get(name, '')).strip():
                x = float(values[name])
                if not math.isfinite(x) or not 0 < x <= upper:
                    raise ValueError(name + ' 启动标量要求 (0,' + str(upper) + ']；运行时另有七轴数组')
        for name in ('feedforward_scale', 'left_feedforward_scale', 'right_feedforward_scale'):
            if str(values.get(name, '')).strip():
                x = float(values[name])
                if not math.isfinite(x) or not 0 <= x <= 2:
                    raise ValueError(name + ' 要求 [0,2]')
        if int(values['update_rate']) <= 0:
            raise ValueError('控制频率必须为正整数')
    if kind == 'ik':
        if values.get('algorithm_mode') == 'precision' and values.get('output_format') != 'joint_reference':
            raise ValueError('precision 必须输出 joint_reference')


def ros_text(value):
    if isinstance(value, bool):
        return str(value).lower()
    if isinstance(value, list):
        return yaml.safe_dump(value, default_flow_style=True).strip()
    return str(value)
