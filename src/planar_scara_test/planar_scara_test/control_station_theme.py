"""Qt stylesheet for the desktop control station."""

CONTROL_STATION_STYLE = """
QWidget {
    background: #14202d;
    color: #e1e9ef;
    font-size: 13px;
}
QLabel#heading {
    font-size: 21px;
    font-weight: 700;
    padding: 8px;
}
QLabel#status {
    background: #203547;
    border: 1px solid #425a69;
    border-radius: 6px;
    padding: 10px;
}
QLabel#turn {
    font-size: 16px;
    font-weight: 600;
}
QPushButton {
    background: #294353;
    border: 1px solid #4c6776;
    border-radius: 5px;
    padding: 8px;
}
QPushButton:hover { background: #365b6b; }
QPushButton:focus, QLineEdit:focus, QComboBox:focus { border-color: #81bbcf; }
QPushButton#start_mode, QPushButton#submit_move { background: #24665c; }
QPushButton#motion_stop { background: #943e40; }
QPushButton#motion_stop:hover { background: #aa4749; }
QPushButton:disabled, QPushButton#start_mode:disabled, QPushButton#submit_move:disabled {
    color: #a7b4bf;
    background: #1b2b38;
}
QLineEdit, QComboBox, QPlainTextEdit, QListWidget, QDoubleSpinBox {
    background: #1d3040;
    border: 1px solid #425a69;
    border-radius: 4px;
    padding: 5px;
}
QGroupBox {
    border: 1px solid #425a69;
    border-radius: 4px;
    margin-top: 9px;
    padding-top: 12px;
}
QGroupBox::title { left: 8px; padding: 0 4px; }
QTabBar::tab { padding: 8px; background: #203547; }
QTabBar::tab:selected { background: #365b6b; }
"""
