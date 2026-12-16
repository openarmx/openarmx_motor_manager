"""Unified launch-plan builder and 250 Hz CAN bus load estimator for OpenArmX."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class ModularLaunchSpec:
    launch_rel_path: str       # e.g. 'launch/openarmx.control_v2.launch.py' or 'launch/modules/left_gripper.launch.py'
    launch_filename: str       # e.g. 'openarmx.control_v2.launch.py' or 'left_gripper.launch.py'
    arguments: dict[str, str]
    expected_controllers: tuple[str, ...]
    mode_label: str


def default_modular_config() -> dict[str, Any]:
    return {
        "topology": "control_v2",      # 'control_v2' | 'solo_left_gripper' | 'solo_right_gripper'
        "enable_left_arm": True,
        "enable_right_arm": True,
        "left_control_mode": "",       # '' = inherit top-level control_mode
        "right_control_mode": "",      # '' = inherit top-level control_mode
        "left_ee_type": "openarmx_hand",
        "right_ee_type": "openarmx_hand",
        "left_gripper_control_mode": "mit",   # hard default 'mit'; explicit optional 'csp'
        "right_gripper_control_mode": "mit",  # hard default 'mit'; explicit optional 'csp'
        "left_gripper_transport": "shared_can",
        "right_gripper_transport": "shared_can",
        "left_gripper_can_interface": "",     # '' = same as left_can_interface
        "right_gripper_can_interface": "",    # '' = same as right_can_interface
        "left_gripper_bus_divider": 5,
        "right_gripper_bus_divider": 5,
        "gripper_controller_mode": "topic",
        "lower_body_slot": "none",
    }


def normalize_modular_config(raw: dict[str, Any] | None) -> dict[str, Any]:
    cfg = default_modular_config()
    if not isinstance(raw, dict):
        return cfg
    topo = str(raw.get("topology", cfg["topology"])).strip().lower()
    if topo in ("control_v2", "solo_left_gripper", "solo_right_gripper"):
        cfg["topology"] = topo
    for key in ("enable_left_arm", "enable_right_arm"):
        if key in raw:
            cfg[key] = bool(raw[key])
    for key in ("left_control_mode", "right_control_mode"):
        val = str(raw.get(key, cfg[key])).strip().lower()
        if val in ("", "mit", "csp", "speed"):
            cfg[key] = val
    for key in ("left_ee_type", "right_ee_type"):
        val = str(raw.get(key, cfg[key])).strip().lower()
        if val in ("openarmx_hand", "none", "external_hand"):
            cfg[key] = val
    for key in ("left_gripper_control_mode", "right_gripper_control_mode"):
        val = str(raw.get(key, cfg[key])).strip().lower()
        if val in ("mit", "csp"):
            cfg[key] = val
    for key in ("left_gripper_transport", "right_gripper_transport"):
        val = str(raw.get(key, cfg[key])).strip().lower()
        if val in ("shared_can", "standalone_can"):
            cfg[key] = val
    for key in ("left_gripper_can_interface", "right_gripper_can_interface"):
        val = str(raw.get(key, cfg[key]) or "").strip()
        cfg[key] = val
    for key in ("left_gripper_bus_divider", "right_gripper_bus_divider"):
        try:
            div = int(raw.get(key, cfg[key]))
            cfg[key] = max(1, min(50, div))
        except (TypeError, ValueError):
            pass
    gmode = str(raw.get("gripper_controller_mode", cfg["gripper_controller_mode"])).strip().lower()
    if gmode in ("topic", "action"):
        cfg["gripper_controller_mode"] = gmode
    slot = str(raw.get("lower_body_slot", cfg["lower_body_slot"])).strip().lower()
    if slot in ("none", "humanoid_stub"):
        cfg["lower_body_slot"] = slot
    return cfg


def estimate_side_bus_load(
    arm_enabled: bool,
    ee_type: str,
    transport: str,
    bus_divider: int,
    update_rate_hz: int = 250,
    can_fd: bool = False,
) -> dict[str, float]:
    """Compute peak wire load (%) and effective Layer-2 Hz under 250 Hz 2-layer scheduling."""
    frame_us = 65.0 if can_fd else 150.0
    tick_us = 1_000_000.0 / max(1, int(update_rate_hz))
    arm_tx = 7 if arm_enabled else 0
    has_can_ee = ee_type == "openarmx_hand"
    ee_shared = has_can_ee and (transport == "shared_can" or not arm_enabled)
    ee_peak_tx = 1 if ee_shared else 0
    peak_tx = arm_tx + ee_peak_tx
    peak_load_pct = (peak_tx * 2.0 * frame_us / tick_us) * 100.0
    ee_hz = (float(update_rate_hz) / max(1, int(bus_divider))) if has_can_ee else 0.0
    return {
        "peak_load_pct": round(peak_load_pct, 1),
        "ee_hz": round(ee_hz, 1),
        "within_redline": peak_load_pct <= 65.0,
    }


def urdf_ee_type(ui_ee_type: str) -> str:
    """Map UI end-effector option to URDF ee_type ('openarmx_hand' or 'none')."""
    return "openarmx_hand" if ui_ee_type == "openarmx_hand" else "none"


def target_can_channels(values: dict[str, Any]) -> tuple[str, ...]:
    """Return deduplicated physical CAN interfaces required by this launch config."""
    if values.get("use_fake_hardware", True):
        return ()
    cfg = normalize_modular_config(values.get("modular_config"))
    left_can = str(values.get("left_can_interface", "can1")).strip() or "can1"
    right_can = str(values.get("right_can_interface", "can0")).strip() or "can0"
    channels: list[str] = []

    def add(channel: str) -> None:
        ch = str(channel or "").strip()
        if ch and ch not in channels:
            channels.append(ch)

    topo = cfg["topology"]
    if topo == "solo_left_gripper":
        add(cfg["left_gripper_can_interface"] or left_can)
        return tuple(channels)
    if topo == "solo_right_gripper":
        add(cfg["right_gripper_can_interface"] or right_can)
        return tuple(channels)

    arm_sel = str(values.get("arm_selection", "both")).strip().lower() or "both"
    if arm_sel in ("both", "right"):
        add(right_can)
        if (
            urdf_ee_type(cfg["right_ee_type"]) == "openarmx_hand"
            and cfg["right_gripper_transport"] == "standalone_can"
            and cfg["right_gripper_can_interface"]
        ):
            add(cfg["right_gripper_can_interface"])
    if arm_sel in ("both", "left"):
        add(left_can)
        if (
            urdf_ee_type(cfg["left_ee_type"]) == "openarmx_hand"
            and cfg["left_gripper_transport"] == "standalone_can"
            and cfg["left_gripper_can_interface"]
        ):
            add(cfg["left_gripper_can_interface"])
    return tuple(channels)


def control_v2_override_arguments(cfg: dict[str, Any]) -> dict[str, str]:
    """Return ONLY non-default per-side overrides for openarmx.control_v2.launch.py."""
    norm = normalize_modular_config(cfg)
    overrides: dict[str, str] = {}
    if norm["left_control_mode"]:
        overrides["left_control_mode"] = norm["left_control_mode"]
    if norm["right_control_mode"]:
        overrides["right_control_mode"] = norm["right_control_mode"]
    left_ee = urdf_ee_type(norm["left_ee_type"])
    right_ee = urdf_ee_type(norm["right_ee_type"])
    if left_ee != "openarmx_hand":
        overrides["left_ee_type"] = left_ee
    if right_ee != "openarmx_hand":
        overrides["right_ee_type"] = right_ee
    # Gripper mode defaults strictly to MIT; inject ONLY when explicitly set to CSP.
    if norm["left_gripper_control_mode"] == "csp":
        overrides["left_gripper_control_mode"] = "csp"
    if norm["right_gripper_control_mode"] == "csp":
        overrides["right_gripper_control_mode"] = "csp"
    if norm["left_gripper_transport"] != "shared_can":
        overrides["left_gripper_transport"] = norm["left_gripper_transport"]
        if norm["left_gripper_can_interface"]:
            overrides["left_gripper_can_interface"] = norm["left_gripper_can_interface"]
    if norm["right_gripper_transport"] != "shared_can":
        overrides["right_gripper_transport"] = norm["right_gripper_transport"]
        if norm["right_gripper_can_interface"]:
            overrides["right_gripper_can_interface"] = norm["right_gripper_can_interface"]
    if int(norm["left_gripper_bus_divider"]) != 5:
        overrides["left_gripper_bus_divider"] = str(int(norm["left_gripper_bus_divider"]))
    if int(norm["right_gripper_bus_divider"]) != 5:
        overrides["right_gripper_bus_divider"] = str(int(norm["right_gripper_bus_divider"]))
    if norm["lower_body_slot"] != "none":
        overrides["lower_body_slot"] = norm["lower_body_slot"]
    return overrides


def build_modular_launch_spec(values: dict[str, Any]) -> ModularLaunchSpec:
    """Resolve standalone / composable module launch specs from normalized config."""
    cfg = normalize_modular_config(values.get("modular_config"))
    use_fake = bool(values.get("use_fake_hardware", True))
    can_fd = bool(values.get("can_fd", False))
    launch_rviz = bool(values.get("launch_rviz", False))
    update_rate = int(values.get("update_rate", 250) or 250)
    namespace = str(values.get("namespace", "")).strip("/")
    left_can = str(values.get("left_can_interface", "can1")).strip() or "can1"
    right_can = str(values.get("right_can_interface", "can0")).strip() or "can0"
    top_mode = str(values.get("control_mode", "mit")).strip().lower() or "mit"
    left_mode = cfg["left_control_mode"] or top_mode
    right_mode = cfg["right_control_mode"] or top_mode
    execution = str(values.get("execution", "forward")).strip().lower()
    robot_controller = (
        "joint_trajectory_controller"
        if execution == "trajectory"
        else "forward_position_controller"
    )
    gripper_mode = cfg["gripper_controller_mode"]
    gripper_suffix = (
        "gripper_forward_position_controller"
        if gripper_mode == "topic"
        else "gripper_controller"
    )

    if cfg["topology"] == "solo_left_gripper":
        en_left, en_right, left_ee, right_ee = False, False, "openarmx_hand", "none"
    elif cfg["topology"] == "solo_right_gripper":
        en_left, en_right, left_ee, right_ee = False, False, "none", "openarmx_hand"
    else:
        en_left = cfg["enable_left_arm"]
        en_right = cfg["enable_right_arm"]
        left_ee = urdf_ee_type(cfg["left_ee_type"])
        right_ee = urdf_ee_type(cfg["right_ee_type"])

    if not en_left and not en_right and left_ee == "none" and right_ee == "none":
        raise ValueError("控制栈至少需要启用一个机械臂或一个夹爪模块。")

    common_args = {
        "use_fake_hardware": "true" if use_fake else "false",
        "can_fd": "true" if can_fd else "false",
        "update_rate": str(update_rate),
        "launch_rviz": "true" if launch_rviz else "false",
    }
    if namespace:
        common_args["namespace"] = namespace

    # 1) Standalone Left Arm only (J1..J7, zero gripper)
    if en_left and not en_right and left_ee == "none" and right_ee == "none":
        args = dict(
            common_args,
            can_interface=left_can,
            control_mode=left_mode,
            robot_controller=robot_controller,
        )
        return ModularLaunchSpec(
            launch_rel_path="launch/modules/left_arm.launch.py",
            launch_filename="left_arm.launch.py",
            arguments=args,
            expected_controllers=("joint_state_broadcaster", f"left_{robot_controller}"),
            mode_label="单左臂独立模块 (J1–J7)",
        )

    # 2) Standalone Right Arm only (J1..J7, zero gripper)
    if en_right and not en_left and left_ee == "none" and right_ee == "none":
        args = dict(
            common_args,
            can_interface=right_can,
            control_mode=right_mode,
            robot_controller=robot_controller,
        )
        return ModularLaunchSpec(
            launch_rel_path="launch/modules/right_arm.launch.py",
            launch_filename="right_arm.launch.py",
            arguments=args,
            expected_controllers=("joint_state_broadcaster", f"right_{robot_controller}"),
            mode_label="单右臂独立模块 (J1–J7)",
        )

    # 3) Standalone Left Gripper only (J8, zero arm)
    if not en_left and not en_right and left_ee == "openarmx_hand" and right_ee == "none":
        left_grip_can = cfg["left_gripper_can_interface"] or left_can
        args = dict(
            common_args,
            transport="standalone_can",
            can_interface=left_grip_can,
            bus_divider=str(cfg["left_gripper_bus_divider"]),
            gripper_controller_mode=gripper_mode,
        )
        if cfg["left_gripper_control_mode"] == "csp":
            args["control_mode"] = "csp"
        return ModularLaunchSpec(
            launch_rel_path="launch/modules/left_gripper.launch.py",
            launch_filename="left_gripper.launch.py",
            arguments=args,
            expected_controllers=("joint_state_broadcaster", f"left_{gripper_suffix}"),
            mode_label="单左夹爪独立模块 (J8)",
        )

    # 4) Standalone Right Gripper only (J8, zero arm)
    if not en_left and not en_right and right_ee == "openarmx_hand" and left_ee == "none":
        right_grip_can = cfg["right_gripper_can_interface"] or right_can
        args = dict(
            common_args,
            transport="standalone_can",
            can_interface=right_grip_can,
            bus_divider=str(cfg["right_gripper_bus_divider"]),
            gripper_controller_mode=gripper_mode,
        )
        if cfg["right_gripper_control_mode"] == "csp":
            args["control_mode"] = "csp"
        return ModularLaunchSpec(
            launch_rel_path="launch/modules/right_gripper.launch.py",
            launch_filename="right_gripper.launch.py",
            arguments=args,
            expected_controllers=("joint_state_broadcaster", f"right_{gripper_suffix}"),
            mode_label="单右夹爪独立模块 (J8)",
        )

    if not en_left and not en_right:
        raise ValueError("同时独立启动左右夹爪请分别在单件模块下启动，或至少启用一条手臂。")

    # 5) Composable bimanual assembly launch
    left_grip_can = (
        (cfg["left_gripper_can_interface"] or left_can)
        if cfg["left_gripper_transport"] == "standalone_can"
        else left_can
    )
    right_grip_can = (
        (cfg["right_gripper_can_interface"] or right_can)
        if cfg["right_gripper_transport"] == "standalone_can"
        else right_can
    )
    args = dict(
        common_args,
        enable_left_arm="true" if en_left else "false",
        enable_right_arm="true" if en_right else "false",
        left_ee_type=left_ee if en_left else "none",
        right_ee_type=right_ee if en_right else "none",
        left_can_interface=left_can,
        right_can_interface=right_can,
        left_control_mode=left_mode,
        right_control_mode=right_mode,
        left_gripper_transport=cfg["left_gripper_transport"],
        right_gripper_transport=cfg["right_gripper_transport"],
        left_gripper_can_interface=left_grip_can,
        right_gripper_can_interface=right_grip_can,
        left_gripper_bus_divider=str(cfg["left_gripper_bus_divider"]),
        right_gripper_bus_divider=str(cfg["right_gripper_bus_divider"]),
        robot_controller=robot_controller,
        gripper_controller_mode=gripper_mode,
    )
    if cfg["left_gripper_control_mode"] == "csp":
        args["left_gripper_control_mode"] = "csp"
    if cfg["right_gripper_control_mode"] == "csp":
        args["right_gripper_control_mode"] = "csp"
    if cfg["lower_body_slot"] != "none":
        args["lower_body_slot"] = cfg["lower_body_slot"]
    expected: list[str] = ["joint_state_broadcaster"]
    if en_left:
        expected.append(f"left_{robot_controller}")
        if left_ee == "openarmx_hand":
            expected.append(f"left_{gripper_suffix}")
    if en_right:
        expected.append(f"right_{robot_controller}")
        if right_ee == "openarmx_hand":
            expected.append(f"right_{gripper_suffix}")

    return ModularLaunchSpec(
        launch_rel_path="launch/assemblies/bimanual.launch.py",
        launch_filename="bimanual.launch.py",
        arguments=args,
        expected_controllers=tuple(expected),
        mode_label="单进程模块化组合装配 (bimanual.launch.py)",
    )
