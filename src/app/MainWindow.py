# ./src/app/MainWindow.py
# Cua so chinh tich hop MapRenderer, SlamMapRenderer, FastSlam1 va QTimer.

from random import randint

from PySide6.QtCore import QSize, Qt, QTimer
from PySide6.QtWidgets import QHBoxLayout, QMainWindow, QVBoxLayout, QWidget

from app.render import MapRenderer, SlamMapRenderer
from core.map import Map
from core.slam import FastSlam1


# =============================================================================
# INTERFACES CUA MainWindow.py
# -----------------------------------------------------------------------------
# Class MainWindow(QMainWindow):
#   [Public]
#   - __init__(app) -> None
#   - GenerateMap() -> None
#   - About() -> None
#   [Private]
#   - _clear_renderers() -> None
#   - _on_slam_tick() -> None
# =============================================================================


class MainWindow(QMainWindow):
    def __init__(self, app):
        super().__init__()
        self.app = app

        # MainWindow
        self.setWindowTitle("asavln")
        self.setObjectName("main_window")

        self.setMinimumSize(QSize(1200, 720))
        self.resize(QSize(1366, 768))

        main_widget = QWidget(self)
        self.setCentralWidget(main_widget)

        self.main_layout = QHBoxLayout(main_widget)

        self.randomMap = QWidget(main_widget)
        self.randomMapLayout = QVBoxLayout(self.randomMap)
        self.slamMap = QWidget(main_widget)
        self.slamMapLayout = QVBoxLayout(self.slamMap)

        self.main_layout.addWidget(self.randomMap, 1)
        self.main_layout.addWidget(self.slamMap, 1)

        # Menubar and Menu
        menu_bar = self.menuBar()

        menu_file = menu_bar.addMenu("File")
        action_quit = menu_file.addAction("Quit")
        action_quit.triggered.connect(self.app.quit)

        menu_scripts = menu_bar.addMenu("Scripts")
        action_generate_map = menu_scripts.addAction("Generate map")
        action_generate_map.triggered.connect(self.GenerateMap)

        menu_about = menu_bar.addAction("About")
        menu_about.triggered.connect(self.About)

        # Renderer & SLAM state
        self.renderer: MapRenderer | None = None
        self.slam_renderer: SlamMapRenderer | None = None
        self.slam: FastSlam1 | None = None
        self._last_phase: str | None = None

        # QTimer lay chu ky tu RELOAD_TIME_MS (200 ms) trong ./src/core/slam.py.
        self.slam_timer = QTimer(self)
        self.slam_timer.timeout.connect(self._on_slam_tick)

    def GenerateMap(self) -> None:
        # All demo's and debug's here
        world = {
            "demo": Map(rows=20, cols=20, seed=randint(1, 36)),
            "seed:8": Map(rows=20, cols=20, seed=8),
            "seed:32": Map(rows=20, cols=20, seed=32),
            "tiny demo": Map(rows=10, cols=10, seed=randint(1, 36)),
        }

        self._clear_renderers()

        selected_world = world["demo"]

        self.renderer = MapRenderer(selected_world)
        self.slam_renderer = SlamMapRenderer(selected_world)

        self.randomMapLayout.addWidget(
            self.renderer,
            alignment=Qt.AlignmentFlag.AlignCenter,
        )
        self.slamMapLayout.addWidget(
            self.slam_renderer,
            alignment=Qt.AlignmentFlag.AlignCenter,
        )

        self.slam = FastSlam1(selected_world)
        self.slam_renderer.setState(self.slam.get_state())

        # De chinh toc do xoay/quet: sua RELOAD_TIME_MS trong ./src/core/slam.py
        # (hoac truyen reload_time_ms=... khi khoi tao FastSlam1 o tren).
        self.slam_timer.start(self.slam.reload_time_ms)

        print(f"Seed: {selected_world.seed}")

    def About(self) -> None:
        pass

    def _clear_renderers(self) -> None:
        self.slam_timer.stop()

        if self.renderer is not None:
            self.randomMapLayout.removeWidget(self.renderer)
            self.renderer.deleteLater()
            self.renderer = None

        if self.slam_renderer is not None:
            self.slamMapLayout.removeWidget(self.slam_renderer)
            self.slam_renderer.deleteLater()
            self.slam_renderer = None

        self.slam = None
        self._last_phase = None

    def _on_slam_tick(self) -> None:
        if self.slam is None or self.slam_renderer is None:
            self.slam_timer.stop()
            return

        state = self.slam.step()
        self.slam_renderer.setState(state)

        if state["done"]:
            self.slam_timer.stop()

        # Debug: trạng thái các ô
        phase = state["phase"]
        counts = state["cell_counts"]
        if state["done"]:
            print(
                f"SLAM done | status={state['status']} | phase={phase} | "
                f"moves={state['step_count']} | "
                f"ticks={state['tick_count']} | "
                f"CCR={state['ccr']:.2%} "
                f"({state['visited_count']}/{state['passable_count']})"
            )
            print(
                f"  unknown={counts['unknown']} | "
                f"scanned_free={counts['scanned_free']} | "
                f"visited={counts['visited']} | "
                f"obstacle={counts['obstacle']}"
            )
            self._last_phase = phase
        elif phase != self._last_phase:
            print(
                f"[SLAM] phase={phase} | tick={state['tick_count']} | "
                f"moves={state['step_count']} | "
                f"unknown={counts['unknown']} | "
                f"scanned_free={counts['scanned_free']} | "
                f"visited={counts['visited']} | "
                f"obstacle={counts['obstacle']}"
            )
            self._last_phase = phase

