# import config

import sys

from PySide6.QtWidgets import QApplication

from app.MainWindow import MainWindow

if __name__ == "__main__":
    app = QApplication(sys.argv)

    window = MainWindow(app)
    window.show()

    sys.exit(app.exec())

