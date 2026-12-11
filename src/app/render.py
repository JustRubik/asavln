from PySide6.QtCore import QRectF
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QWidget


class MapRenderer(QWidget):
    CELL_SIZE = 32

    FREE_COLORS = (
        QColor("#FFFFFF"),
        QColor("#b1e6b8"),
    )

    OBSTACLE_COLOR = QColor("#202020")
    GRID_COLOR = QColor("#B0B0B0")
    BOUNDARY_COLOR = QColor("#E53935")

    def __init__(self, world, parent=None):
        super().__init__(parent)

        self.world = world

        self.setMinimumSize(
            world.cols * self.CELL_SIZE,
            world.rows * self.CELL_SIZE,
        )

        self.setWindowTitle("Map Renderer")

    def sizeHint(self):
        from PySide6.QtCore import QSize

        return QSize(
            self.world.cols * self.CELL_SIZE,
            self.world.rows * self.CELL_SIZE,
        )

    def paintEvent(self, event):
        painter = QPainter(self)

        painter.setRenderHint(
            QPainter.RenderHint.Antialiasing,
            False,
        )

        self._draw_cells(painter)
        self._draw_grid(painter)
        self._draw_boundary(painter)

        painter.end()

    def _draw_cells(self, painter):
        for r in range(self.world.rows):
            for c in range(self.world.cols):
                x = c * self.CELL_SIZE
                y = r * self.CELL_SIZE

                if self.world.is_obstacle(r, c):
                    color = self.OBSTACLE_COLOR
                else:
                    color = self.FREE_COLORS[(r + c) % 2]

                painter.fillRect(
                    QRectF(
                        x,
                        y,
                        self.CELL_SIZE,
                        self.CELL_SIZE,
                    ),
                    color,
                )

    def _draw_grid(self, painter):
        pen = QPen(self.GRID_COLOR)
        pen.setWidth(1)

        painter.setPen(pen)

        width = self.world.cols * self.CELL_SIZE
        height = self.world.rows * self.CELL_SIZE

        for c in range(self.world.cols + 1):
            x = c * self.CELL_SIZE
            painter.drawLine(
                x,
                0,
                x,
                height,
            )

        for r in range(self.world.rows + 1):
            y = r * self.CELL_SIZE
            painter.drawLine(
                0,
                y,
                width,
                y,
            )

    def _draw_boundary(self, painter):
        pen = QPen(self.BOUNDARY_COLOR)
        pen.setWidth(3)

        painter.setPen(pen)

        width = self.world.cols * self.CELL_SIZE
        height = self.world.rows * self.CELL_SIZE

        painter.drawRect(
            QRectF(
                1.5,
                1.5,
                width - 3,
                height - 3,
            )
        )

    def refresh(self):
        self.update()
