# import os
# import string
# import sys

from random import randint

from PySide6.QtCore import QSize
# from PySide6.QtGui import QWindow
from PySide6.QtWidgets import QHBoxLayout, QLayout, QMainWindow, QVBoxLayout, QWidget

from app.render import MapRenderer
from core.map import Map

# from config import ROOT


class MainWindow(QMainWindow):
    def __init__(self, app):
        super().__init__()
        self.app = app

        # MainWindow
        self.setWindowTitle("asavln")
        self.setObjectName("main_window")

        self.setMinimumSize(QSize(1200, 720))
        self.resize(QSize(1366, 768))

        # icon_path = Path(__file__).parent / "Assets" / "logo.png"
        # self.setWindowIcon(QIcon(str(icon_path)))

        main_widget = QWidget(self)
        self.setCentralWidget(main_widget)

        self.main_layout = QHBoxLayout(main_widget)

        self.randomMap = QWidget(main_widget)
        self.randomMapLayout = QVBoxLayout(self.randomMap)
        self.slamMap = QWidget(main_widget)
        self.slamMapLayout = QVBoxLayout(self.slamMap)

        self.main_layout.addWidget(self.randomMap)
        self.main_layout.addWidget(self.slamMap)

        # Menubar and Menu
        menu_bar = self.menuBar()

        menu_file = menu_bar.addMenu("File")
        # Sẽ bổ sung sau
        action_quit = menu_file.addAction("Quit")
        action_quit.triggered.connect(self.app.quit)

        menu_scripts = menu_bar.addMenu("Scripts")
        action_generate_map = menu_scripts.addAction("Generate map")
        action_generate_map.triggered.connect(self.GenerateMap)
        # Sẽ bổ sung sau

        menu_about = menu_bar.addAction("About")
        menu_about.triggered.connect(self.About)

        # Renderer
        self.renderer = None

    def GenerateMap(self):
        # All demo's and debug's here
        world = {
            "demo": Map(rows=20, cols=20, seed=randint(1, 36)),
            "seed:8": Map(rows=20, cols=20, seed=8),
            "seed:32": Map(rows=20, cols=20, seed=32),
            "tiny demo": Map(rows=10, cols=10, seed=randint(1, 36)),
        }

        if self.renderer is not None:
            self.randomMapLayout.removeWidget(self.renderer)
            self.renderer.deleteLater()
            self.renderer = None

        self.renderer = MapRenderer(world["tiny demo"])
        self.randomMapLayout.addWidget(self.renderer)

        # Debug: get seed
        print(f"Seed: {self.renderer.world.seed}")

    def About(self):
        pass
