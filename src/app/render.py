# ./src/app/render.py
# Renderer PySide6 cho map goc (MapRenderer) va slamMap (SlamMapRenderer).
# Hai widget dat song song trong self.randomMapLayout va self.slamMapLayout cua MainWindow.

from __future__ import annotations

import math
from typing import Any

from PySide6.QtCore import QPointF, QRectF, QSize, Qt
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QWidget


# =============================================================================
# INTERFACES CUA render.py
# -----------------------------------------------------------------------------
# 1. Class _BaseMapRenderer(QWidget):
#    [Public]
#    - __init__(world, title: str, parent=None)
#    - setMap(world) -> None
#    - sizeHint() -> QSize
#    - refresh() -> None
#    [Private]
#    - _cell_rect(r: int, c: int) -> QRectF
#    - _cell_center(r: int, c: int) -> QPointF
#    - _fill_cell(painter: QPainter, r: int, c: int, color: QColor) -> None
#    - _draw_boundary(painter: QPainter) -> None
#
# 2. Class MapRenderer(_BaseMapRenderer):
#    [Public]
#    - __init__(world, parent=None)
#    - paintEvent(event) -> None
#    [Private]
#    - _draw_cells(painter: QPainter) -> None
#
# 3. Class SlamMapRenderer(_BaseMapRenderer):
#    [Public]
#    - __init__(world, state: dict[str, Any] | None = None, parent=None)
#    - setMap(world) -> None
#    - setState(state: dict[str, Any] | None) -> None
#    - clearState() -> None
#    - paintEvent(event) -> None
#    [Private]
#    - _draw_slam_cells(painter: QPainter) -> None
#    - _draw_lidar_overlay(painter: QPainter) -> None
#    - _draw_path(painter: QPainter) -> None
#    - _draw_landmarks(painter: QPainter) -> None
#    - _draw_robot(painter: QPainter) -> None
#    - _draw_best_particle_pose(painter: QPainter) -> None
#    - _in_bounds(r: int, c: int) -> bool
# =============================================================================


class _BaseMapRenderer(QWidget):
    # Lop nen dung chung kich thuoc cell, bang mau va khung bien do 3px.

    CELL_SIZE = 28

    FREE_COLORS = (
        QColor("#FFFFFF"),
        QColor("#B1E6B8"),
    )

    OBSTACLE_COLOR = QColor("#202020")
    GRID_COLOR = QColor("#B0B0B0")
    BOUNDARY_COLOR = QColor("#E53935")
    BOUNDARY_WIDTH_PX = 3

    def __init__(self, world, title="Map Renderer", parent=None):
        super().__init__(parent)

        self.world = world

        self.setMinimumSize(
            world.cols * self.CELL_SIZE,
            world.rows * self.CELL_SIZE,
        )

        self.setWindowTitle(title)

    def setMap(self, world):
        self.world = world
        self.setMinimumSize(
            world.cols * self.CELL_SIZE,
            world.rows * self.CELL_SIZE,
        )
        self.updateGeometry()
        self.update()

    def sizeHint(self):
        return QSize(
            self.world.cols * self.CELL_SIZE,
            self.world.rows * self.CELL_SIZE,
        )

    def _cell_rect(self, r, c):
        return QRectF(
            c * self.CELL_SIZE,
            r * self.CELL_SIZE,
            self.CELL_SIZE,
            self.CELL_SIZE,
        )

    def _cell_center(self, r, c):
        return QPointF(
            (c + 0.5) * self.CELL_SIZE,
            (r + 0.5) * self.CELL_SIZE,
        )

    def _fill_cell(self, painter, r, c, color):
        painter.fillRect(self._cell_rect(r, c), color)

    def _draw_boundary(self, painter):
        pen = QPen(self.BOUNDARY_COLOR)
        pen.setWidth(self.BOUNDARY_WIDTH_PX)

        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)

        width = self.world.cols * self.CELL_SIZE
        height = self.world.rows * self.CELL_SIZE
        half = self.BOUNDARY_WIDTH_PX / 2.0

        painter.drawRect(
            QRectF(
                half,
                half,
                width - self.BOUNDARY_WIDTH_PX,
                height - self.BOUNDARY_WIDTH_PX,
            )
        )

    def refresh(self):
        self.update()


class MapRenderer(_BaseMapRenderer):
    # Giu nguyen hanh vi va interface cu cho randomMap trong MainWindow.

    def __init__(self, world, parent=None):
        super().__init__(world, title="Map Renderer", parent=parent)

    def paintEvent(self, event):
        painter = QPainter(self)

        painter.setRenderHint(
            QPainter.RenderHint.Antialiasing,
            False,
        )

        self._draw_cells(painter)
        self._draw_boundary(painter)

        painter.end()

    def _draw_cells(self, painter):
        for r in range(self.world.rows):
            for c in range(self.world.cols):
                if self.world.is_obstacle(r, c):
                    color = self.OBSTACLE_COLOR
                else:
                    color = self.FREE_COLORS[(r + c) % 2]

                self._fill_cell(painter, r, c, color)


class SlamMapRenderer(_BaseMapRenderer):
    # Ve slamMap song song voi MapRenderer, tach mau 4 trang thai o:
    #   - Chua quet ("?")            : xam nhat (#E0E0E0)
    #   - Da quet, chua di qua (" ") : trang (#FFFFFF)
    #   - Da quet & da di qua (".")  : xanh la rat nhat (#E8F5E9)
    #   - Vat can da quet ("#")      : den (#202020)
    #   - Vung LiDAR                 : lop phu trong suot lam nhat mau o
    #   - Duong di                   : net lien xanh nuoc bien (#0000FF), rong 3px
    #   - Robot                      : hinh tron vang (co the doi sang cam) R=10px + mui ten
    #   - Pose best particle         : vong net dut magenta + vach huong (debug nhieu)

    UNKNOWN_COLOR = QColor("#E0E0E0")       # chua quet ("?")
    SCANNED_FREE_COLOR = QColor("#FFFFFF")  # da quet trong, chua di qua (" ")
    VISITED_COLOR = QColor("#E8F5E9")       # da quet va da di qua (".")

    # Lop phu trong suot cho vung LiDAR (doi thanh QColor(255, 255, 255, 110)
    # neu chi muon lam nhat o den).
    LIDAR_OVERLAY_COLOR = QColor(210, 232, 255, 95)

    # Duong di mac dinh (override theo state["path_color"], state["path_width_px"]).
    DEFAULT_PATH_COLOR = QColor("#0000FF")
    DEFAULT_PATH_WIDTH_PX = 3

    # Robot: hinh tron ban kinh 10px + mui ten chi huong.
    ROBOT_RADIUS = 10.0
    ROBOT_COLOR = QColor("#FDD835")         # vang; doi sang cam: QColor("#FB8C00")
    ROBOT_OUTLINE_COLOR = QColor("#333333")
    ROBOT_ARROW_COLOR = QColor("#202020")

    # Debug nhieu: hien pose cua best particle (va landmark neu bat SHOW_LANDMARKS).
    SHOW_BEST_POSE = True
    POSE_COLOR = QColor("#D81B60")
    POSE_RING_RADIUS = 12.0

    SHOW_LANDMARKS = False
    LANDMARK_COLOR = QColor("#00ACC1")
    LANDMARK_RADIUS = 3.0

    def __init__(self, world, state: dict[str, Any] | None = None, parent=None):
        super().__init__(world, title="SLAM Map Renderer", parent=parent)
        self.state: dict[str, Any] | None = state

    def setMap(self, world):
        self.state = None
        super().setMap(world)

    def setState(self, state: dict[str, Any] | None):
        self.state = state
        self.update()

    def clearState(self):
        self.state = None
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)

        painter.setRenderHint(QPainter.RenderHint.Antialiasing, False)
        self._draw_slam_cells(painter)
        if self.state is not None:
            self._draw_lidar_overlay(painter)

            painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
            self._draw_path(painter)
            if self.SHOW_LANDMARKS:
                self._draw_landmarks(painter)
            self._draw_robot(painter)
            if self.SHOW_BEST_POSE:
                self._draw_best_particle_pose(painter)

        painter.setRenderHint(QPainter.RenderHint.Antialiasing, False)
        self._draw_boundary(painter)

        painter.end()

    def _draw_slam_cells(self, painter):
        state = self.state
        slam_grid = state.get("slam_grid") if state is not None else None

        for r in range(self.world.rows):
            for c in range(self.world.cols):
                if (
                    slam_grid is not None
                    and r < len(slam_grid)
                    and c < len(slam_grid[r])
                ):
                    cell = slam_grid[r][c]
                else:
                    cell = "?"

                if cell == "#":
                    color = self.OBSTACLE_COLOR
                elif cell == ".":
                    color = self.VISITED_COLOR
                elif cell == " ":
                    color = self.SCANNED_FREE_COLOR
                else:
                    color = self.UNKNOWN_COLOR

                self._fill_cell(painter, r, c, color)

    def _draw_lidar_overlay(self, painter):
        state = self.state
        if state is None:
            return
        for r, c in state.get("lidar_cells", []):
            if not self._in_bounds(r, c):
                continue
            self._fill_cell(painter, r, c, self.LIDAR_OVERLAY_COLOR)

    def _draw_path(self, painter):
        state = self.state
        if state is None:
            return
        path = state.get("path", [])
        if len(path) < 2:
            return

        color = QColor(state.get("path_color", self.DEFAULT_PATH_COLOR.name()))
        width = state.get("path_width_px", self.DEFAULT_PATH_WIDTH_PX)

        pen = QPen(color)
        pen.setWidth(width)
        pen.setStyle(Qt.PenStyle.SolidLine)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)

        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)

        poly_path = QPainterPath()
        first_r, first_c = path[0]
        poly_path.moveTo(self._cell_center(first_r, first_c))
        for r, c in path[1:]:
            poly_path.lineTo(self._cell_center(r, c))

        painter.drawPath(poly_path)

    def _draw_landmarks(self, painter):
        state = self.state
        if state is None:
            return
        landmarks = state.get("landmarks", [])
        if not landmarks:
            return

        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(self.LANDMARK_COLOR)

        for lm_r, lm_c in landmarks:
            center = QPointF(
                (lm_c + 0.5) * self.CELL_SIZE,
                (lm_r + 0.5) * self.CELL_SIZE,
            )
            painter.drawEllipse(center, self.LANDMARK_RADIUS, self.LANDMARK_RADIUS)

    def _draw_robot(self, painter):
        state = self.state
        if state is None:
            return
        pos = state.get("pos")
        direction = state.get("direction")
        if pos is None or direction is None:
            return

        center = self._cell_center(pos[0], pos[1])
        cx, cy = center.x(), center.y()

        outline_pen = QPen(self.ROBOT_OUTLINE_COLOR)
        outline_pen.setWidthF(1.5)
        painter.setPen(outline_pen)
        painter.setBrush(self.ROBOT_COLOR)
        painter.drawEllipse(center, self.ROBOT_RADIUS, self.ROBOT_RADIUS)

        dr, dc = direction
        length = math.hypot(dr, dc)
        if length == 0.0:
            return
        ux, uy = dc / length, dr / length
        px, py = -uy, ux

        shaft_pen = QPen(self.ROBOT_ARROW_COLOR)
        shaft_pen.setWidthF(2.0)
        shaft_pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(shaft_pen)
        painter.drawLine(
            QPointF(cx - ux * 6.0, cy - uy * 6.0),
            QPointF(cx - ux * 1.5, cy - uy * 1.5),
        )

        tip = QPointF(cx + ux * 7.0, cy + uy * 7.0)
        base_left = QPointF(cx - ux * 2.5 + px * 4.5, cy - uy * 2.5 + py * 4.5)
        base_right = QPointF(cx - ux * 2.5 - px * 4.5, cy - uy * 2.5 - py * 4.5)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(self.ROBOT_ARROW_COLOR)
        painter.drawPolygon(QPolygonF([tip, base_left, base_right]))

    def _draw_best_particle_pose(self, painter):
        state = self.state
        if state is None:
            return
        pose = state.get("best_particle_pose")
        if pose is None:
            return

        pr, pc, theta = pose
        center = QPointF(
            (pc + 0.5) * self.CELL_SIZE,
            (pr + 0.5) * self.CELL_SIZE,
        )

        ring_pen = QPen(self.POSE_COLOR)
        ring_pen.setWidthF(1.5)
        ring_pen.setStyle(Qt.PenStyle.DashLine)
        painter.setPen(ring_pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(center, self.POSE_RING_RADIUS, self.POSE_RING_RADIUS)

        dir_pen = QPen(self.POSE_COLOR)
        dir_pen.setWidthF(1.5)
        painter.setPen(dir_pen)
        painter.drawLine(
            QPointF(
                center.x() + math.cos(theta) * (self.POSE_RING_RADIUS - 3.0),
                center.y() + math.sin(theta) * (self.POSE_RING_RADIUS - 3.0),
            ),
            QPointF(
                center.x() + math.cos(theta) * (self.POSE_RING_RADIUS + 4.0),
                center.y() + math.sin(theta) * (self.POSE_RING_RADIUS + 4.0),
            ),
        )

    def _in_bounds(self, r, c):
        return 0 <= r < self.world.rows and 0 <= c < self.world.cols

