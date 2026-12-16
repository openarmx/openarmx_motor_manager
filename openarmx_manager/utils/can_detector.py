#!/usr/bin/env python
# -*- coding: utf-8 -*-

# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
# https://www.openarmx.com
#
# This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
# 4.0 International License (CC BY-NC-SA 4.0).
#
# To view a copy of this license, visit:
# http://creativecommons.org/licenses/by-nc-sa/4.0/
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.


'''
@File    :   can_detector.py
@Time    :   2026/01/05 18:45:26
@Author  :   Wei Lindong 
@Desc    :   CAN接口检测器
'''



import os
import shutil
import subprocess
import re
import json
from typing import List, Tuple, Dict


def _resolve_ip_binary() -> str:
    for candidate in (shutil.which('ip'), '/usr/sbin/ip', '/sbin/ip'):
        if candidate and os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return 'ip'


def _read_sysfs_can_status(interface: str) -> Dict[str, any]:
    """Read authoritative kernel IFF_UP / operstate directly from /sys/class/net."""
    net_path = os.path.join('/sys/class/net', interface)
    if not os.path.isdir(net_path):
        return {'exists': False, 'state': 'UNKNOWN'}
    state = 'UNKNOWN'
    try:
        with open(os.path.join(net_path, 'flags'), 'r', encoding='utf-8') as f:
            flags_val = int(f.read().strip(), 0)
        state = 'UP' if (flags_val & 0x1) else 'DOWN'
    except (OSError, ValueError):
        pass
    if state == 'UNKNOWN':
        try:
            with open(os.path.join(net_path, 'operstate'), 'r', encoding='utf-8') as f:
                op = f.read().strip().lower()
            if op == 'up':
                state = 'UP'
            elif op == 'down':
                state = 'DOWN'
        except OSError:
            pass
    return {'exists': True, 'state': state}


class CANDetector:
    """CAN接口检测器"""

    @staticmethod
    def detect_can_interfaces() -> List[str]:
        """检测系统中所有可用的CAN接口

        Returns:
            List[str]: CAN接口列表，如 ['can0', 'can1', 'can2', 'can3']
        """
        can_interfaces = []

        try:
            # 方法1: 使用 ip link show
            result = subprocess.run(
                [_resolve_ip_binary(), 'link', 'show'],
                capture_output=True,
                text=True,
                timeout=5
            )

            if result.returncode == 0:
                # 匹配 can0, can1, can2 等
                can_pattern = re.compile(r'\d+:\s+(can\d+):')
                matches = can_pattern.findall(result.stdout)
                can_interfaces.extend(matches)

        except Exception as e:
            print(f"检测CAN接口失败 (ip link): {e}")

        # 方法2: 检查 /sys/class/net/ 目录
        try:
            net_dir = '/sys/class/net/'
            if os.path.exists(net_dir):
                for interface in os.listdir(net_dir):
                    if interface.startswith('can'):
                        if interface not in can_interfaces:
                            can_interfaces.append(interface)
        except Exception as e:
            print(f"检测CAN接口失败 (sys/class/net): {e}")

        # 排序并去重
        can_interfaces = sorted(list(set(can_interfaces)))

        return can_interfaces

    @staticmethod
    def check_can_status(interface: str) -> Dict[str, any]:
        """检查CAN接口状态

        Args:
            interface: CAN接口名称，如 'can0'

        Returns:
            Dict: 状态信息
                {
                    'exists': bool,
                    'state': str,  # 'UP', 'DOWN', 'UNKNOWN'
                    'can_state': str,
                    'bitrate': int or None,
                    'error_count': int or None
                }
        """
        status = {
            'exists': False,
            'state': 'UNKNOWN',
            'can_state': 'UNKNOWN',
            'bitrate': None,
            'error_count': None
        }
        ip_bin = _resolve_ip_binary()

        try:
            # 检查接口是否存在（优先使用 ip -json，兼容单元测试 mock）
            result = subprocess.run(
                [ip_bin, '-details', '-statistics', '-json', 'link', 'show', 'dev', interface],
                capture_output=True,
                text=True,
                timeout=5
            )

            if result.returncode == 0 and result.stdout:
                rows = json.loads(result.stdout)
                if rows:
                    item = rows[0] or {}
                    status['exists'] = True
                    flags = item.get('flags') or []
                    operstate = str(item.get('operstate') or '').upper()
                    # SocketCAN often has operstate UNKNOWN while IFF_UP is set.
                    status['state'] = 'UP' if ('UP' in flags or operstate == 'UP') else 'DOWN'
                    linkinfo = item.get('linkinfo') or {}
                    data = linkinfo.get('info_data') or {}
                    status['can_state'] = data.get('state') or 'UNKNOWN'
                    bittiming = data.get('bittiming') or {}
                    status['bitrate'] = bittiming.get('bitrate')
                    errors = item.get('stats64') or item.get('stats') or {}
                    status['error_count'] = sum(
                        ((errors.get(direction) or {}).get('errors') or 0)
                        for direction in ('rx', 'tx')
                    )
                    return status

        except Exception as e:
            print(f"检查CAN状态失败: {e}")

        # 回退1: 直接读取内核 /sys/class/net/<interface>/flags（不受 PATH / ip -json 异常影响）
        sysfs = _read_sysfs_can_status(interface)
        if sysfs['exists']:
            status['exists'] = True
            status['state'] = sysfs['state']
            # 回退2: 尝试用文本版 ip -details link show 补充 can_state / bitrate
            try:
                text_res = subprocess.run(
                    [ip_bin, '-details', 'link', 'show', 'dev', interface],
                    capture_output=True,
                    text=True,
                    timeout=3
                )
                if text_res.returncode == 0 and text_res.stdout:
                    m_state = re.search(r'\bcan\s+state\s+([A-Z-]+)', text_res.stdout)
                    if m_state:
                        status['can_state'] = m_state.group(1)
                    m_rate = re.search(r'\bbitrate\s+(\d+)', text_res.stdout)
                    if m_rate:
                        status['bitrate'] = int(m_rate.group(1))
            except Exception:
                pass

        return status

    @staticmethod
    def check_all_can_statuses() -> Dict[str, Dict[str, any]]:
        """Batch-query all host SocketCAN interfaces in a single `ip` invocation."""
        statuses: Dict[str, Dict[str, any]] = {}
        ip_bin = _resolve_ip_binary()
        try:
            result = subprocess.run(
                [ip_bin, '-details', '-statistics', '-json', 'link', 'show', 'type', 'can'],
                capture_output=True,
                text=True,
                timeout=5,
            )
            if result.returncode == 0 and result.stdout:
                rows = json.loads(result.stdout)
                for item in rows or ():
                    if not isinstance(item, dict):
                        continue
                    name = str(item.get('ifname') or '').strip()
                    if not name:
                        continue
                    flags = item.get('flags') or []
                    operstate = str(item.get('operstate') or '').upper()
                    linkinfo = item.get('linkinfo') or {}
                    data = linkinfo.get('info_data') or {}
                    bittiming = data.get('bittiming') or {}
                    errors = item.get('stats64') or item.get('stats') or {}
                    statuses[name] = {
                        'exists': True,
                        'state': 'UP' if ('UP' in flags or operstate == 'UP') else 'DOWN',
                        'can_state': data.get('state') or 'UNKNOWN',
                        'bitrate': bittiming.get('bitrate'),
                        'error_count': sum(
                            ((errors.get(direction) or {}).get('errors') or 0)
                            for direction in ('rx', 'tx')
                        ),
                    }
        except Exception:
            pass
        return statuses

    @staticmethod
    def auto_pair_can_interfaces(interfaces: List[str]) -> List[Tuple[str, str]]:
        """自动配对CAN接口

        按照顺序配对：(can0, can1), (can2, can3), (can4, can5) ...

        Args:
            interfaces: CAN接口列表

        Returns:
            List[Tuple[str, str]]: 配对列表，如 [('can0', 'can1'), ('can2', 'can3')]
        """
        pairs = []

        # 按数字排序
        sorted_interfaces = sorted(interfaces, key=lambda x: int(re.findall(r'\d+', x)[0]) if re.findall(r'\d+', x) else 0)

        # 两两配对
        for i in range(0, len(sorted_interfaces), 2):
            if i + 1 < len(sorted_interfaces):
                pairs.append((sorted_interfaces[i], sorted_interfaces[i + 1]))

        return pairs

    @staticmethod
    def get_unpaired_interfaces(interfaces: List[str], pairs: List[Tuple[str, str]]) -> List[str]:
        """获取未配对的CAN接口

        Args:
            interfaces: 所有CAN接口
            pairs: 已配对的接口

        Returns:
            List[str]: 未配对的接口
        """
        paired_interfaces = set()
        for pair in pairs:
            paired_interfaces.add(pair[0])
            paired_interfaces.add(pair[1])

        unpaired = [iface for iface in interfaces if iface not in paired_interfaces]
        return unpaired

    @staticmethod
    def validate_can_pair(right_channel: str, left_channel: str) -> Tuple[bool, str]:
        """验证CAN配对是否有效

        Args:
            right_channel: 右臂CAN通道
            left_channel: 左臂CAN通道

        Returns:
            Tuple[bool, str]: (是否有效, 错误信息)
        """
        # 检查是否为空
        if not right_channel or not left_channel:
            return False, "CAN通道不能为空"

        # 检查是否相同
        if right_channel == left_channel:
            return False, "左右CAN通道不能相同"

        # 检查格式
        can_pattern = re.compile(r'^can\d+$')
        if not can_pattern.match(right_channel):
            return False, f"无效的CAN通道格式: {right_channel}"
        if not can_pattern.match(left_channel):
            return False, f"无效的CAN通道格式: {left_channel}"

        # 检查是否存在
        available = CANDetector.detect_can_interfaces()
        if right_channel not in available:
            return False, f"CAN接口不存在: {right_channel}"
        if left_channel not in available:
            return False, f"CAN接口不存在: {left_channel}"

        return True, ""


# 测试代码
if __name__ == '__main__':
    print("=" * 60)
    print("CAN接口检测")
    print("=" * 60)

    # 检测所有CAN接口
    interfaces = CANDetector.detect_can_interfaces()
    print(f"\n检测到的CAN接口: {interfaces}")

    # 自动配对
    if interfaces:
        pairs = CANDetector.auto_pair_can_interfaces(interfaces)
        print(f"\n自动配对结果: {pairs}")

        # 检查未配对的接口
        unpaired = CANDetector.get_unpaired_interfaces(interfaces, pairs)
        if unpaired:
            print(f"未配对的接口: {unpaired}")

        # 检查每个接口的状态
        print("\nCAN接口状态:")
        for iface in interfaces:
            status = CANDetector.check_can_status(iface)
            print(f"  {iface}: {status}")

    else:
        print("\n未检测到任何CAN接口")
