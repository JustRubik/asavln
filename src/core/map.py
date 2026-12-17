from dataclasses import dataclass
from random import Random
from collections import deque


FREE = 0
OBSTACLE = 1

OBSTACLE_PROBABILITY = 0.18
MAX_OBSTACLE_RATIO = 0.42

CHUNK_SIZES = (3, 2)


@dataclass(frozen=True)
class Chunk:
    cells: tuple[tuple[int, int], ...]
    size: int


class Map:
    def __init__(
        self,
        rows: int,
        cols: int,
        seed: int | None = None,
        max_chunk_retries: int = 4,
        max_map_attempts: int = 100,
    ):
        if rows < 10 or cols < 10:
            raise ValueError("Map rows or cols must be at leaste 10 cells")

        self.rows = rows
        self.cols = cols

        self.rng = Random(seed)

        self.max_chunk_retries = max_chunk_retries
        self.max_map_attempts = max_map_attempts

        self.grid = []
        self.chunks = []

        self.generate()

    # --------------------------------------------------
    # Chunk generation
    # --------------------------------------------------

    def _build_chunks(self):
        assigned = [
            [False] * self.cols
            for _ in range(self.rows)
        ]

        chunks = []

        def add_chunk(cells, size):
            for r, c in cells:
                assigned[r][c] = True

            chunks.append(Chunk(tuple(cells), size))

        # Create 3x3 and 2x2 chunks.
        for size in CHUNK_SIZES:
            for r in range(self.rows - size + 1):
                for c in range(self.cols - size + 1):

                    cells = [
                        (r + dr, c + dc)
                        for dr in range(size)
                        for dc in range(size)
                    ]

                    if all(
                        not assigned[rr][cc]
                        for rr, cc in cells
                    ):
                        add_chunk(cells, size)

        # Find connected components of remaining cells.
        visited = [
            [False] * self.cols
            for _ in range(self.rows)
        ]

        directions = (
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1),
        )

        for r in range(self.rows):
            for c in range(self.cols):

                if assigned[r][c] or visited[r][c]:
                    continue

                component = []
                queue = deque([(r, c)])
                visited[r][c] = True

                while queue:
                    cr, cc = queue.popleft()
                    component.append((cr, cc))

                    for dr, dc in directions:
                        nr = cr + dr
                        nc = cc + dc

                        if not (
                            0 <= nr < self.rows
                            and 0 <= nc < self.cols
                        ):
                            continue

                        if assigned[nr][nc] or visited[nr][nc]:
                            continue

                        visited[nr][nc] = True
                        queue.append((nr, nc))

                add_chunk(component, 1)

        return chunks

    # --------------------------------------------------
    # Obstacle generation
    # --------------------------------------------------

    def _randomize_chunks(self):
        self.grid = [
            [FREE] * self.cols
            for _ in range(self.rows)
        ]

        for chunk in self.chunks:
            for r, c in chunk.cells:
                if self.rng.random() < OBSTACLE_PROBABILITY:
                    self.grid[r][c] = OBSTACLE

    # --------------------------------------------------
    # Neighbors
    # --------------------------------------------------

    def _neighbors(self, r, c):
        for dr, dc in (
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1),
        ):
            nr = r + dr
            nc = c + dc

            if (
                0 <= nr < self.rows
                and 0 <= nc < self.cols
            ):
                yield nr, nc

    # --------------------------------------------------
    # Remove isolated free cells
    # --------------------------------------------------

    def _remove_isolated(self):
        isolated = []

        for r in range(self.rows):
            for c in range(self.cols):

                if self.grid[r][c] != FREE:
                    continue

                has_free_neighbor = any(
                    self.grid[nr][nc] == FREE
                    for nr, nc in self._neighbors(r, c)
                )

                if not has_free_neighbor:
                    isolated.append((r, c))

        for r, c in isolated:
            self.grid[r][c] = OBSTACLE

        return bool(isolated)

    # --------------------------------------------------
    # Find free cells reachable from map boundary
    # --------------------------------------------------

    def _find_boundary_reachable(self):
        visited = [
            [False] * self.cols
            for _ in range(self.rows)
        ]

        queue = deque()

        def add(r, c):
            if (
                self.grid[r][c] == FREE
                and not visited[r][c]
            ):
                visited[r][c] = True
                queue.append((r, c))

        # Add all free boundary cells.
        for c in range(self.cols):
            add(0, c)
            add(self.rows - 1, c)

        for r in range(self.rows):
            add(r, 0)
            add(r, self.cols - 1)

        while queue:
            r, c = queue.popleft()

            for nr, nc in self._neighbors(r, c):
                add(nr, nc)

        return visited

    # --------------------------------------------------
    # Remove enclosed free regions
    # --------------------------------------------------

    def _remove_enclosed(self):
        reachable = self._find_boundary_reachable()

        changed = False

        for r in range(self.rows):
            for c in range(self.cols):

                if (
                    self.grid[r][c] == FREE
                    and not reachable[r][c]
                ):
                    self.grid[r][c] = OBSTACLE
                    changed = True

        return changed

    # --------------------------------------------------
    # Post-processing
    # --------------------------------------------------

    def _process_obstacles(self):
        while True:
            isolated = self._remove_isolated()
            enclosed = self._remove_enclosed()

            if not isolated and not enclosed:
                break

    # --------------------------------------------------
    # Statistics
    # --------------------------------------------------

    @property
    def obstacle_count(self):
        return sum(
            cell == OBSTACLE
            for row in self.grid
            for cell in row
        )

    @property
    def free_count(self):
        return self.rows * self.cols - self.obstacle_count

    @property
    def obstacle_ratio(self):
        return self.obstacle_count / (self.rows * self.cols)

    # --------------------------------------------------
    # Map generation
    # --------------------------------------------------

    def generate(self):
        self.chunks = self._build_chunks()

        for _ in range(self.max_map_attempts):

            for _ in range(self.max_chunk_retries + 1):

                self._randomize_chunks()
                self._process_obstacles()

                if self.obstacle_ratio <= MAX_OBSTACLE_RATIO:
                    return

        raise RuntimeError(
            "Unable to generate a valid map. "
            "Try different dimensions or generation parameters."
        )

    # --------------------------------------------------
    # Boundary
    # --------------------------------------------------

    def is_boundary(self, r, c):
        return (
            r == 0
            or c == 0
            or r == self.rows - 1
            or c == self.cols - 1
        )

    # --------------------------------------------------
    # Cell access
    # --------------------------------------------------

    def is_obstacle(self, r, c):
        return self.grid[r][c] == OBSTACLE

    def set_obstacle(self, r, c, value=True):
        self.grid[r][c] = OBSTACLE if value else FREE


# # Debug map.py
# # Using in main.py
#
# from core.map import Map
#
# world = Map(
#     rows=30,
#     cols=40,
#     seed=42,
# )
#
# print(world.grid)
# print(world.chunks)
#
# print("Obstacles:", world.obstacle_count)
# print("Free:", world.free_count)
# print("Ratio:", world.obstacle_ratio)

