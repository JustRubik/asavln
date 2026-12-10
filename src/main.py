# import config
#
# import sys
#
# from PySide6.QtWidgets import QApplication
# from app.ui import MainWindow
#
# if __name__ == "__main__":
#     app = QApplication(sys.argv)
#
#     window = MainWindow()
#     window.show()
#
#     sys.exit(app.exec())

from core.map import Map

world = Map(
    rows=30,
    cols=40,
    seed=42,
)

print(world.grid)
print(world.chunks)

print("Obstacles:", world.obstacle_count)
print("Free:", world.free_count)
print("Ratio:", world.obstacle_ratio)
