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
@File    :   config_manager.py
@Time    :   2025/12/24
@Author  :   Claude
@Desc    :   配置文件管理器
'''

import os
import yaml
from pathlib import Path


import copy
import tempfile
import time
from importlib.resources import files
from openarmx_manager.paths import (
    DEFAULT_MOVEIT_SCRIPTS,
    config_directory,
    resolve_workspace_path,
    to_workspace_relative_path,
    workspace_setup_path,
)


def _merge_defaults(defaults, values):
    result = copy.deepcopy(defaults)
    for key, value in values.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _merge_defaults(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


def _normalize_script_path(script_type, raw_path):
    """Normalize workspace script paths to relative paths and auto-heal stale paths."""
    text = str(raw_path or "").strip()
    if not text:
        return ""
    resolved = resolve_workspace_path(text)
    if resolved.exists():
        return to_workspace_relative_path(str(resolved))
    default_rel = DEFAULT_MOVEIT_SCRIPTS.get(script_type, "")
    if default_rel and resolve_workspace_path(default_rel).exists():
        return default_rel
    return to_workspace_relative_path(text)


class ConfigManager:
    """配置文件管理器"""

    def __init__(self, config_file="config.yaml", *, legacy_file=None):
        requested = Path(config_file).expanduser()
        explicit_path = requested.is_absolute() or requested.parent != Path(".")
        self.config_file = requested if explicit_path else config_directory() / requested.name
        self.config_dir = self.config_file.parent
        self.legacy_file = (
            Path(legacy_file).expanduser()
            if legacy_file is not None
            else Path(__file__).with_name("config.yaml")
        )
        self._allow_legacy_migration = not explicit_path or legacy_file is not None
        self.config_error = ""
        self.migrated_from = None
        self._paths_healed = False
        defaults_text = files(__package__).joinpath("defaults.yaml").read_text(encoding="utf-8")
        self.default_config = yaml.safe_load(defaults_text)
        if not isinstance(self.default_config, dict):
            raise ValueError("Packaged configuration defaults must be a mapping")
        self.default_config["schema_version"] = 1
        self.config = self.load_config()
        if self.migrated_from is not None or self._paths_healed:
            self.save_config()

    def _normalize_config_paths(self, merged):
        changed = False
        for section in ("scripts", "default_scripts"):
            entries = merged.get(section)
            if not isinstance(entries, dict):
                continue
            for script_type in tuple(entries.keys()):
                old_val = entries.get(script_type, "")
                new_val = _normalize_script_path(script_type, old_val)
                if new_val != old_val:
                    entries[script_type] = new_val
                    changed = True
        ros_consoles = merged.get("ros_consoles")
        if isinstance(ros_consoles, dict):
            default_ws_setup = to_workspace_relative_path(str(workspace_setup_path()))
            for console_cfg in ros_consoles.values():
                if not isinstance(console_cfg, dict):
                    continue
                raw_ws = str(console_cfg.get("workspace_setup", "") or "").strip()
                if not raw_ws:
                    continue
                resolved_ws = resolve_workspace_path(raw_ws)
                if resolved_ws.exists():
                    norm_ws = to_workspace_relative_path(str(resolved_ws))
                elif resolve_workspace_path(default_ws_setup).exists():
                    norm_ws = default_ws_setup
                else:
                    norm_ws = to_workspace_relative_path(raw_ws)
                if norm_ws != raw_ws:
                    console_cfg["workspace_setup"] = norm_ws
                    changed = True
        return changed


    def load_config(self):
        candidate = self.config_file
        migrating = False
        if not candidate.exists():
            if self._allow_legacy_migration and self.legacy_file.is_file():
                candidate = self.legacy_file
                migrating = True
            else:
                return copy.deepcopy(self.default_config)
        try:
            values = yaml.safe_load(candidate.read_text(encoding="utf-8"))
            if not isinstance(values, dict):
                raise ValueError("User configuration must be a mapping")
            merged = _merge_defaults(self.default_config, values)
            if self._normalize_config_paths(merged) and not migrating:
                self._paths_healed = True
            if migrating:
                self._backup_existing(candidate, "migration")
                self.migrated_from = str(candidate)
            return merged
        except Exception as error:
            self.config_error = (
                "Unable to load configuration " + str(candidate) + ": " + type(error).__name__
            )
            if candidate == self.config_file and candidate.is_file():
                self._backup_existing(candidate, "invalid")
            return copy.deepcopy(self.default_config)


    def save_config(self, sync: bool = False):
        temporary = None
        try:
            self.config_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
            descriptor, temporary = tempfile.mkstemp(
                prefix=".openarmx-config-", suffix=".yaml", dir=self.config_dir
            )
            with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
                yaml.safe_dump(self.config, stream, allow_unicode=True, sort_keys=False)
                stream.flush()
                if sync:
                    os.fsync(stream.fileno())
            os.replace(temporary, self.config_file)
            return True
        except Exception as error:
            self.config_error = "Unable to save configuration: " + type(error).__name__
            print(self.config_error)
            return False
        finally:
            if temporary is not None:
                Path(temporary).unlink(missing_ok=True)

    def _backup_existing(self, source, reason):
        directory = self.config_dir / "backups"
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        destination = directory / (
            source.name + "." + reason + "." + str(time.time_ns()) + ".yaml"
        )
        descriptor = os.open(destination, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(source.read_bytes())
        return destination


    def is_first_run(self):
        """检查是否首次运行

        Returns:
            bool: 是否首次运行
        """
        return self.config.get('first_run', True)

    def set_first_run_completed(self):
        """标记首次运行已完成"""
        self.config['first_run'] = False
        self.save_config()

    def get_script_path(self, script_type):
        """获取脚本路径（优先以工作区相对路径表示）

        Args:
            script_type: 脚本类型 ('moveit_sim' 或 'moveit_can')

        Returns:
            str: 脚本路径
        """
        return self.config['scripts'].get(script_type, '')

    def resolve_script_path(self, script_type):
        """解析脚本路径为可执行的文件系统绝对路径"""
        raw = self.get_script_path(script_type)
        if not raw:
            return ''
        return str(resolve_workspace_path(raw))

    def set_script_path(self, script_type, path):
        """设置脚本路径（工作区内路径自动规范化为相对路径）

        Args:
            script_type: 脚本类型 ('moveit_sim' 或 'moveit_can')
            path: 脚本路径
        """
        self.config['scripts'][script_type] = to_workspace_relative_path(path) if path else ''

    def get_language(self):
        """获取语言设置

        Returns:
            str: 语言代码
        """
        language = self.config.get('language', 'zh_CN')
        return language if language in ('zh_CN', 'en_US') else 'zh_CN'

    def set_language(self, language):
        """设置语言

        Args:
            language: 语言代码
        """
        self.config['language'] = language if language in ('zh_CN', 'en_US') else 'zh_CN'
        self.save_config()

    def get_can_channels(self):
        """获取CAN通道配置

        Returns:
            dict: CAN通道配置
        """
        return self.config.get('last_can_channels', {'right': 'can0', 'left': 'can1'})

    def set_can_channels(self, right, left):
        """设置CAN通道

        Args:
            right: 右臂CAN通道
            left: 左臂CAN通道
        """
        self.config['last_can_channels'] = {'right': right, 'left': left}
        self.save_config()

    def get_default_script_path(self, script_type):
        """获取默认脚本路径（优先返回工作区相对路径）

        Args:
            script_type: 脚本类型 ('moveit_sim' 或 'moveit_can')

        Returns:
            str: 默认脚本路径
        """
        if 'default_scripts' not in self.config:
            self.config['default_scripts'] = dict(DEFAULT_MOVEIT_SCRIPTS)
        value = self.config['default_scripts'].get(script_type, '')
        return value or DEFAULT_MOVEIT_SCRIPTS.get(script_type, '')

    def set_default_script_path(self, script_type, path):
        """设置默认脚本路径（工作区内路径自动规范化为相对路径）

        Args:
            script_type: 脚本类型 ('moveit_sim' 或 'moveit_can')
            path: 脚本路径
        """
        if 'default_scripts' not in self.config:
            self.config['default_scripts'] = dict(DEFAULT_MOVEIT_SCRIPTS)
        self.config['default_scripts'][script_type] = to_workspace_relative_path(path) if path else ''

    def get_sudo_password(self):
        """获取sudo密码

        Returns:
            str: sudo密码
        """
        return self.config.get('sudo_password', '')

    def set_sudo_password(self, password):
        """设置sudo密码

        Args:
            password: sudo密码
        """
        self.config['sudo_password'] = password
        self.save_config()

    def has_sudo_password(self):
        """检查是否已保存sudo密码

        Returns:
            bool: 是否已保存密码
        """
        return bool(self.config.get('sudo_password', ''))

    def get_default_password(self):
        """获取默认密码（首次配置时的密码）

        Returns:
            str: 默认密码
        """
        return self.config.get('default_password', '')

    def set_default_password(self, password):
        """设置默认密码（首次配置时的密码）

        Args:
            password: 默认密码
        """
        self.config['default_password'] = password
        self.save_config()

    def reset_to_defaults(self):
        """重置为默认配置（恢复到首次配置时的所有设置）"""
        # 保存默认脚本路径（为空时回退到工作区默认相对路径）
        default_scripts = {
            key: self.get_default_script_path(key)
            for key in DEFAULT_MOVEIT_SCRIPTS
        }

        # 保存默认密码
        default_password = self.config.get('default_password', '')

        # 将当前脚本路径恢复为默认路径
        self.config['scripts'] = default_scripts.copy()

        # 将当前密码恢复为默认密码
        self.config['sudo_password'] = default_password

        self.save_config()
