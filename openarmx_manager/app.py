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
@File    :   app.py
@Time    :   2026/01/05 18:43:53
@Author  :   Wei Lindong 
@Desc    :   电机管理系统入口
'''

import signal
import sys
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from openarmx_manager.ui.MainUI_MultiRobot import MainUI_MultiRobot


def main():
    """主函数"""
    app = QApplication(sys.argv)
    app.setApplicationName("OpenArmX Manager")
    app.setOrganizationName("OpenArmX")

    # 创建并显示主窗口
    window = MainUI_MultiRobot()
    window.show()

    # Handle terminal Ctrl+C / SIGTERM cleanly through closeEvent so owned ROS
    # process groups are stopped before the GUI exits.
    signal_exit = {'requested': False}

    def _request_signal_close(_signum, _frame):
        signal_exit['requested'] = True

    signal.signal(signal.SIGINT, _request_signal_close)
    signal.signal(signal.SIGTERM, _request_signal_close)
    pulse = QTimer()
    pulse.setInterval(200)

    def _poll_signal():
        if signal_exit['requested']:
            signal_exit['requested'] = False
            window.close()

    pulse.timeout.connect(_poll_signal)
    pulse.start()

    sys.exit(app.exec())


if __name__ == '__main__':
    main()
