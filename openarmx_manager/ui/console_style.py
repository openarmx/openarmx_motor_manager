"""Shared visual language for the sidebar console (no hardware side effects)."""
from pathlib import Path

from PySide6.QtCore import QByteArray, QEvent, QObject, QTimer, Qt
from PySide6.QtGui import QIcon, QPainter, QPixmap
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (
    QAbstractButton,
    QAbstractScrollArea,
    QAbstractSpinBox,
    QApplication,
    QComboBox,
    QLineEdit,
)

_TEXTURE_DIR = Path(__file__).resolve().parent / 'texture'


class _NoWheelChangeFilter(QObject):
    """Block accidental mouse-wheel value changes on combo/spin boxes while keeping page scroll."""

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Type.Wheel:
            target = None
            if isinstance(obj, (QComboBox, QAbstractSpinBox)):
                target = obj
            elif isinstance(obj, QLineEdit) and isinstance(obj.parentWidget(), QAbstractSpinBox):
                target = obj.parentWidget()
            if target is not None:
                scroll_area = target.parentWidget()
                while scroll_area is not None and not isinstance(scroll_area, QAbstractScrollArea):
                    scroll_area = scroll_area.parentWidget()
                if scroll_area is not None:
                    QApplication.sendEvent(scroll_area.viewport(), event)
                else:
                    event.ignore()
                return True
        return super().eventFilter(obj, event)


def install_no_wheel_change_filter(app=None) -> None:
    """Install the global wheel-guard filter once on the active QApplication."""
    target_app = app or QApplication.instance()
    if target_app is None or getattr(target_app, '_openarmx_no_wheel_filter', None) is not None:
        return
    flt = _NoWheelChangeFilter(target_app)
    target_app.installEventFilter(flt)
    target_app._openarmx_no_wheel_filter = flt


def flash_button_text(button, flash_text: str, duration_ms: int = 900) -> None:
    """Temporarily display feedback text on a button while preserving its base label."""
    if button is None:
        return
    if button.property('_flash_orig_text') is None:
        button.setProperty('_flash_orig_text', button.text())
    token = int(button.property('_flash_token') or 0) + 1
    button.setProperty('_flash_token', token)
    button.setText(flash_text)

    def _restore():
        try:
            if button.property('_flash_token') != token:
                return
            orig = button.property('_flash_orig_text')
            button.setProperty('_flash_orig_text', None)
            if orig is not None and button.text() == flash_text:
                button.setText(orig)
        except RuntimeError:
            return

    QTimer.singleShot(duration_ms, _restore)


def apply_pointing_hand_cursors(root) -> None:
    """Give interactive buttons a pointing-hand cursor without overriding custom cursors."""
    for button in root.findChildren(QAbstractButton):
        if button.cursor().shape() == Qt.CursorShape.ArrowCursor:
            button.setCursor(Qt.CursorShape.PointingHandCursor)


def line_icon(name, color='#61718c'):
    paths = {
        'overview': '<rect x="3" y="3" width="6" height="6" rx="1"/><rect x="13" y="3" width="6" height="6" rx="1"/><rect x="3" y="13" width="6" height="6" rx="1"/><rect x="13" y="13" width="6" height="6" rx="1"/>',
        'motor': '<path d="M3 6h6m4 0h8M3 16h10m4 0h4"/><circle cx="11" cy="6" r="2"/><circle cx="15" cy="16" r="2"/>',
        'power': '<path d="M12 2v9M6 5a9 9 0 1 0 12 0"/>',
        'moveit': '<path d="M5 5h13M5 12h13M5 19h13"/><circle cx="18" cy="5" r="2"/><circle cx="5" cy="12" r="2"/><circle cx="18" cy="19" r="2"/>',
        'vr': '<rect x="2" y="7" width="20" height="10" rx="4"/><path d="M8 11h1m6 0h1M7 7V4m10 3V4m-7 13 2-3 2 3"/>',
        'ik': '<path d="m4 19 5-7-3-6 10-2 4 7-6 7H4"/><circle cx="9" cy="12" r="2"/><circle cx="16" cy="4" r="2"/>',
        'trajectory': '<path d="M4 18c3-8 6-12 16-12"/><circle cx="4" cy="18" r="2"/><circle cx="12" cy="9" r="2"/><circle cx="20" cy="6" r="2"/>',
        'diagnostic': '<path d="M2 12h4l3-8 5 16 3-8h5"/>',
        'robot': '<rect x="4" y="7" width="16" height="13" rx="3"/><path d="M12 7V3m-2 0h4M1 11v5m22-5v5M8 11v3m8-3v3m-8 3h8"/>',
        'gear': '<circle cx="12" cy="12" r="4"/><path d="m10 2 4 0 1 3 3 1 3 3-1 3 1 3-3 3-3 1-1 3h-4l-1-3-3-1-3-3 1-3-1-3 3-3 3-1z"/>',
        'refresh': '<path d="M20 7v5h-5M4 17v-5h5M6 6a8 8 0 0 1 13 3M18 18a8 8 0 0 1-13-3"/>',
        'language': '<circle cx="12" cy="12" r="9"/><path d="M3 12h18M12 3a15 15 0 0 1 0 18M12 3a15 15 0 0 0 0 18"/>',
    }
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24"><g fill="none" stroke="{color}" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">{paths.get(name, paths["overview"])}</g></svg>'
    pix = QPixmap(48, 48)
    pix.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pix)
    QSvgRenderer(QByteArray(svg.encode())).render(painter)
    painter.end()
    return QIcon(pix)


def apply_console_style(window):
    chevron_down = (_TEXTURE_DIR / 'chevron_down.svg').as_posix()
    spin_up = (_TEXTURE_DIR / 'spin_up.svg').as_posix()
    spin_down = (_TEXTURE_DIR / 'spin_down.svg').as_posix()
    style = '''
        QMainWindow, QDialog { background:#f3f5fa; color:#20334e; }
        QWidget { font-family:"Noto Sans CJK SC","Noto Sans",sans-serif; font-size:14px; color:#20334e; }
        QWidget#brandHeader, QWidget#consoleSidebar { background:white; border-bottom:1px solid #dce3ee; }
        QLabel#brandName { font-size:19px; font-weight:700; padding:4px 10px; }
        QLabel#brandNote { color:#7b889d; font-size:12px; }
        QMenuBar { background:transparent; padding:5px 0; color:#5e708d; }
        QMenuBar::item { padding:8px 10px; background:transparent; }
        QMenuBar::item:selected { background:#eaf0ff; border-radius:5px; }
        QMenu { background:white; border:1px solid #d8e1ed; padding:6px; }
        QMenu::item { padding:8px 22px; } QMenu::item:selected {background:#eaf0ff;}
        QTabWidget::pane { border:0; background:#f3f5fa; }
        QTabBar { background:white; }
        QTabBar::tab { background:white; color:#62748e; padding:12px 19px; border-bottom:2px solid #e2e7f0; }
        QTabBar::tab:selected { color:#3c58c8; background:#ebefff; border-bottom:2px solid #4b63d6; }
        QTabBar::tab:hover { background:#f2f5ff; }
        QPushButton, QToolButton { background:white; min-height:28px; padding:7px 13px; border:1px solid #dce3ee; border-radius:7px; }
        QPushButton:hover, QToolButton:hover { background:#f0f4ff; border-color:#aabde4; }
        QPushButton:pressed, QToolButton:pressed { background:#e2eafa; }
        QPushButton:disabled, QToolButton:disabled { background:#f7f8fb; color:#9ba5b4; border-color:#e6eaf1; }
        QPushButton#primaryButton { background:#4561cf; color:white; border-color:#4561cf; }
        QPushButton#primaryButton:hover { background:#3854c2; border-color:#3854c2; }
        QPushButton#primaryButton:pressed { background:#2c44a3; border-color:#2c44a3; }
        QPushButton#primaryButton:disabled {background:#e6eaf4; color:#96a1b6; border-color:#e1e6ee;}
        QPushButton#softButton {background:#eaf0ff;color:#3f59cb;border-color:#eaf0ff;}
        QPushButton#softButton:hover { background:#dce6ff; border-color:#adc0f0; }
        QPushButton#softButton:pressed { background:#cbd9ff; border-color:#9bb2ec; }
        QPushButton#softButton:disabled { background:#f4f6fb; color:#9ba5b4; border-color:#e6eaf1; }
        QPushButton#linkButton {background:#edf2ff;color:#3c58c8;border:1px solid #d6dff5;border-radius:7px;padding:7px 13px;font-weight:600;}
        QPushButton#linkButton:hover {background:#e3eaff;border-color:#9fb2e7;color:#304fc3;}
        QPushButton#linkButton:pressed {background:#d8e2ff;}
        QToolButton#ikHelpButton {background:#edf2ff;color:#3c58c8;border:1px solid #c9d6f4;border-radius:17px;min-width:32px;max-width:32px;min-height:32px;max-height:32px;padding:0;font-size:18px;font-weight:700;}
        QToolButton#ikHelpButton:hover {background:#dfe8ff;border-color:#8ea7e5;color:#304fc3;}
        QToolButton#ikHelpButton:pressed {background:#d1ddff;}
        QPushButton#dangerButton { background:#fff8f8; color:#c44749; border-color:#ebcccc; }
        QPushButton#dangerButton:hover { background:#ffecec; border-color:#dfa5a5; }
        QPushButton#dangerButton:pressed { background:#f9dada; border-color:#d18d8d; }
        QPushButton#dangerButton:disabled { background:#f8f6f6; color:#b59c9d; border-color:#ece4e4; }
        QFrame#rosOptionsCard {background:white;border:1px solid #e0e6f0;border-radius:10px;}
        QFrame#rosOptionsCard[running="true"] {border:1px solid #70b789;background:#fbfffc;}
        QPushButton#launchChoice {padding:6px 10px;background:#f6f8fc;color:#61718c;}
        QPushButton#launchChoice:hover:!checked { background:#edf2ff; border-color:#b8c8ee; }
        QPushButton#launchChoice:pressed { background:#dce6ff; border-color:#8fa6e3; }
        QPushButton#launchChoice:checked {background:#e8edff;border-color:#9aaee9;color:#334fc0;font-weight:600;}
        QPushButton#launchChoice:disabled {background:#f7f8fb;color:#a5adba;border-color:#e6eaf1;}
        QPushButton#launchChoice[activeSelection="true"] {background:#e5f5ea;border-color:#69ad7f;color:#267043;font-weight:700;}
        QPushButton#launchChoice:disabled[activeSelection="true"] {background:#ebf6ee;border-color:#8ec29f;color:#3c7a55;font-weight:700;}
        QLabel#stateCard[running="true"] {background:#e6f5ea;color:#246b43;border:1px solid #93c9a4;}
        QPushButton#addRobotButton {background:#eaf0ff;color:#3c58c8;border:1px solid #d6dff5;margin:3px 8px;}
        QPushButton#addRobotButton:hover {background:#dfe7ff;border-color:#b6c6ef;}
        QPushButton#addRobotButton:pressed {background:#cfdcff;}
        QToolButton#languageButton {background:#f7f9fd;color:#536887;border:1px solid #dce3ee;border-radius:8px;padding:5px 9px;min-height:26px;}
        QToolButton#languageButton:hover {background:#eaf0ff;border-color:#aabde4;color:#3c58c8;}
        QToolButton#languageButton:pressed {background:#dce6ff;}
        QToolButton#languageButton::menu-indicator {image:none;width:0px;}
        QPushButton#welcomeAddRobotButton {background:#4561cf;color:white;border:1px solid #4561cf;border-radius:10px;font-size:17px;font-weight:600;min-height:32px;padding:12px 32px;}
        QPushButton#welcomeAddRobotButton:hover {background:#3854c2;border-color:#3854c2;}
        QPushButton#welcomeAddRobotButton:pressed {background:#2f48ac;}
        QPushButton#welcomeAddRobotButton:focus {border:2px solid #263f9c;}
        QLabel#welcomeGuide {color:#65758c;font-size:13px;}
        QLabel#welcomeHeading {font-size:28px;font-weight:700;color:#203b5b;}
        QPushButton#sidebarParametersButton {background:#f5f7fc;color:#536887;border:1px solid #e0e6f0;text-align:left;padding:12px 10px;}
        QPushButton#sidebarParametersButton:hover {background:#eaf0ff;border-color:#bdcbed;color:#3c58c8;}
        QPushButton#sidebarParametersButton:pressed {background:#dce6ff;}
        QWidget#workspaceBody, QStackedWidget {background:#f3f5fa;}
        QWidget#consoleSidebar {border:0; border-right:1px solid #dde4ef;}
        QLabel#robotIdentity {padding:20px 13px 18px;font-size:15px;border-bottom:1px solid #e3e8f1;}
        QListWidget#consoleNavigation {border:0;background:white;padding:10px 8px;outline:0;}
        QListWidget#consoleNavigation::item {height:30px;padding:10px 11px;margin:3px 0;border-radius:8px;color:#647693;}
        QListWidget#consoleNavigation::item:selected {color:#3c58c8;background:#eaf0ff;}
        QListWidget#consoleNavigation::item:hover:!selected {background:#f5f7fb;}
        QLabel#contextStrip {padding:10px 2px;color:#647693;font-size:13px;}
        QLabel#pageTitle {font-size:22px;font-weight:600;padding:0;margin:0;}
        QLabel#pageSubtitle {color:#74839b;padding:3px 0 10px;}
        QLabel#sectionTitle {font-size:15px;font-weight:600;color:#304b70;padding:10px 0 6px;}
        QLabel#stateCard {padding:12px;background:#eaf0fc;border-radius:8px;color:#4d6486;}
        QScrollArea#deviceConnections, QScrollArea#deviceConnections > QWidget > QWidget {background:transparent;}
        QFrame#canStatusCard, QFrame#deviceOperations, QFrame#motorStatusCard {background:white;border:1px solid #e0e6f0;border-radius:12px;}
        QFrame#deviceNote {background:#edf1f8;border:0;border-radius:9px;}
        QFrame#deviceDivider {background:#edf0f6;border:0;}
        QLabel#cardTitle {font-size:15px;font-weight:600;color:#304563;}
        QLabel#channelPill {background:#eef2fa;color:#526789;border-radius:5px;padding:3px 9px;font-size:12px;}
        QLabel#canStateValue {font-size:25px;font-weight:600;color:#63738b;padding:6px 0;}
        QLabel#canStateValue[tone="online"] {color:#21775c;}
        QLabel#canStateValue[tone="warning"] {color:#ac641b;}
        QLabel#cardDetail {color:#65758c;font-size:13px;line-height:1.5;}
        QLabel#deviceMuted {color:#7b889b;font-size:12px;}
        QLabel#parameterStatus {background:#f5f7fb;color:#536887;border:1px solid #e1e7f0;border-radius:6px;padding:6px 9px;}
        QFrame#parameterInfoCard {background:#f7f9fd;border:1px solid #e0e6f0;border-radius:8px;}
        QToolButton#parameterInfoToggle {background:transparent;border:0;text-align:left;color:#536887;padding:2px 0;min-height:24px;font-weight:600;}
        QToolButton#parameterInfoToggle:hover {color:#3c58c8;}
        QToolButton#parameterInfoToggle:pressed {color:#2c44a3;}
        QLabel#parameterInfoText {color:#65758c;font-size:12px;padding:1px 0;}
        QListWidget#diagnosticsProcessList {background:white;border:1px solid #e0e6f0;border-radius:8px;padding:4px;}
        QListWidget#diagnosticsProcessList::item {padding:7px 8px;border-radius:5px;color:#536887;}
        QListWidget#diagnosticsProcessList::item:selected {background:#fff0d9;color:#7d571f;}
        QLabel#statusBadge {background:#e9edf5;color:#66758d;border-radius:5px;padding:5px 10px;font-size:12px;}
        QLabel#statusBadge[tone="online"] {background:#e4f2eb;color:#287158;}
        QLabel#statusBadge[tone="warning"] {background:#fff0d9;color:#96611e;}
        QFrame#hostCanCard {background:white;border:1px solid #e0e6f0;border-radius:12px;}
        QFrame#hostCanItem {background:#f8fafe;border:1px solid #e3e9f3;border-radius:8px;}
        QFrame#hostCanItem[tone="online"] {background:#f4fbf7;border-color:#c6e6d5;}
        QFrame#hostCanItem[tone="warning"] {background:#fff9f0;border-color:#edd3aa;}
        QPushButton#continuousMonitorButton:checked {background:#e6f5ea;color:#1f6f43;border-color:#6fb58a;font-weight:600;}
        QPushButton#continuousMonitorButton:checked:hover {background:#daf0e1;border-color:#54a272;}
        QLabel#deviceScope {background:#fff5e2;color:#92662b;border-radius:6px;padding:9px 11px;font-size:13px;}
        QToolButton#deviceHelpToggle {background:transparent;border:0;text-align:left;color:#586e90;padding:2px 0;min-height:24px;}
        QToolButton#deviceHelpToggle:hover {color:#3c58c8;}
        QToolButton#deviceHelpToggle:pressed {color:#2c44a3;}
        QFrame#commandHelpHeader {background:#f7f9fd;border:1px solid #e0e6f0;border-radius:10px;}
        QToolButton#sectionToggle {background:transparent;border:0;text-align:left;color:#536887;padding:5px 3px;min-height:28px;}
        QToolButton#sectionToggle:hover {background:#eef3ff;color:#3c58c8;border-radius:6px;}
        QToolButton#sectionToggle:pressed {background:#e2eafa;color:#2c44a3;border-radius:6px;}
        QGroupBox {background:white;border:1px solid #e0e6f0;border-radius:9px;margin-top:18px;padding:14px 10px 10px;}
        QGroupBox::title {subcontrol-origin:margin;left:12px;padding:0 5px;color:#526988;}
        QGroupBox#maintenanceControls, QGroupBox#maintenanceMonitor, QGroupBox#consoleLogs {background:transparent;border:0;margin:0;padding:0;}
        QGroupBox#maintenanceControls::title, QGroupBox#maintenanceMonitor::title, QGroupBox#consoleLogs::title {color:transparent;}
        QLineEdit {background:white;border:1px solid #dce3ee;border-radius:6px;min-height:28px;padding:4px 8px;selection-background-color:#e3ebff;selection-color:#28459f;}
        QComboBox {background:white;border:1px solid #dce3ee;border-radius:6px;min-height:28px;padding:4px 28px 4px 8px;selection-background-color:#e3ebff;selection-color:#28459f;}
        QComboBox:hover {border-color:#b5c5e4;}
        QComboBox:focus {border-color:#5b77db;}
        QComboBox:disabled {background:#f7f8fb;color:#9ba5b4;border-color:#e6eaf1;}
        QComboBox::drop-down {subcontrol-origin:padding;subcontrol-position:top right;width:26px;border:0;border-left:1px solid #e6ebf4;border-top-right-radius:6px;border-bottom-right-radius:6px;background:#f8fafe;}
        QComboBox::drop-down:hover {background:#edf2ff;}
        QComboBox::down-arrow {image:url("__CHEVRON_DOWN__");width:12px;height:12px;}
        QSpinBox,QDoubleSpinBox {background:white;border:1px solid #dce3ee;border-radius:6px;min-height:28px;padding:4px 24px 4px 8px;selection-background-color:#e3ebff;selection-color:#28459f;}
        QSpinBox:hover,QDoubleSpinBox:hover {border-color:#b5c5e4;}
        QSpinBox:focus,QDoubleSpinBox:focus {border-color:#5b77db;}
        QSpinBox:disabled,QDoubleSpinBox:disabled {background:#f7f8fb;color:#9ba5b4;border-color:#e6eaf1;}
        QSpinBox::up-button,QDoubleSpinBox::up-button {subcontrol-origin:border;subcontrol-position:top right;width:21px;border-left:1px solid #dce3ee;border-bottom:1px solid #e6ebf4;border-top-right-radius:6px;background:#f8fafe;}
        QSpinBox::down-button,QDoubleSpinBox::down-button {subcontrol-origin:border;subcontrol-position:bottom right;width:21px;border-left:1px solid #dce3ee;border-bottom-right-radius:6px;background:#f8fafe;}
        QSpinBox::up-button:hover,QDoubleSpinBox::up-button:hover,QSpinBox::down-button:hover,QDoubleSpinBox::down-button:hover {background:#edf2ff;}
        QSpinBox::up-button:pressed,QDoubleSpinBox::up-button:pressed,QSpinBox::down-button:pressed,QDoubleSpinBox::down-button:pressed {background:#dce6ff;}
        QSpinBox::up-arrow,QDoubleSpinBox::up-arrow {image:url("__SPIN_UP__");width:10px;height:7px;}
        QSpinBox::down-arrow,QDoubleSpinBox::down-arrow {image:url("__SPIN_DOWN__");width:10px;height:7px;}
        QComboBox QAbstractItemView {background:white;selection-background-color:#eaf0ff;selection-color:#304fbe;}
        QScrollArea {background:transparent;border:0;}
        QTableView {background:white;alternate-background-color:#fafbfe;gridline-color:#e2e7f0;border:1px solid #dbe3ef;border-radius:7px;selection-background-color:#eaf0ff;selection-color:#20334e;}
        QHeaderView::section {background:#f3f6fb;color:#637896;padding:10px 7px;border:0;border-bottom:1px solid #dbe3ef;}
        QTableView::item {padding:7px;border:0;border-bottom:1px solid #e5eaf2;}
        QPlainTextEdit {background:white;border:1px solid #e0e6f0;border-radius:7px;padding:6px;}
        QSplitter::handle:vertical {height:3px;background:#e1e7f1;}
        QScrollBar:vertical {background:#f4f6fa;width:9px;} QScrollBar::handle:vertical {background:#cbd5e5;min-height:28px;border-radius:4px;}
        QToolTip {background:#243751;color:white;border:0;padding:7px;}
    '''
    style = (
        style.replace('__CHEVRON_DOWN__', chevron_down)
        .replace('__SPIN_UP__', spin_up)
        .replace('__SPIN_DOWN__', spin_down)
    )
    window.setStyleSheet(style)
    install_no_wheel_change_filter()
