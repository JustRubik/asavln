import sys
import os

from config import ROOT

from PySide6.QtWidgets import (
    QApplication,
    QLabel,
    # QLabel,
    # QLineEdit,
    QMainWindow,
    # QVBoxLayout,
    # QWidget,
    # QPushButton,
    QWidget,
)

from PySide6.QtGui import (
    QPixmap,
)

from PySide6.QtCore import (
    QSize,
)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        
        self.setWindowTitle("asavln")

        self.setFixedSize(QSize(1200, 700))

        self.label = QLabel()
        # self.label.setText(os.getcwd())
        self.label.setScaledContents(True)
        self.label.setPixmap(QPixmap(str(ROOT / "tmp/altos-odyssey-chasm-jump.jpg")))

        self.setCentralWidget(self.label)

