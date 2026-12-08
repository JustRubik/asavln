import sys

from PySide6.QtWidgets import (
    QApplication,
    # QLabel,
    # QLineEdit,
    QMainWindow,
    # QVBoxLayout,
    # QWidget,
    # QPushButton,
)

from PySide6.QtCore import (
    QSize,
)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        
        self.setFixedSize(QSize(400, 300))

        print("HELLO")
