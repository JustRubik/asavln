from dataclasses import dataclass
from random import Random
from collections import deque


FREE = 0
OBSTACLE = 1

OBSTACLE_PROBABILITY = 0.22
MAX_OBSTACLE_RATIO = 0.40
CHUNK_SIZE = 5


@dataclass(frozen=True)
class Chunk:
    cells: tuple[tuple[int, int], ...]
    size: int = CHUNK_SIZE


class Map:
    def __init__(
        self,
        rows: int,
        cols: int,
        seed: int | None = None,
        max_chunk_retries: int = 4,
        max_map_attempts: int = 100,
    ):
        # Round dimensions down to multiples of 5.
        self.rows = rows - rows % CHUNK_SIZE
        self.cols = cols - cols % CHUNK_SIZE

        if self.rows < 1 or self.cols < 1:
            raise ValueError(
                "Map dimensions must be positive "
                "after normalization."
            )

        self.seed = seed
        self.rng = Random(self.seed)

        self.max_chunk_retries = max_chunk_retries
        self.max_map_attempts = max_map_attempts

        self.grid = []
        self.chunks = []
        self.chunk_ids = []

        self.generate()

    # --------------------------------------------------
    # Chunk generation
    # --------------------------------------------------

    def _build_chunks(self):
        chunks = []
        self.chunk_ids = [
            [0] * self.cols
            for _ in range(self.rows)
        ]

        chunk_id = 0

        for r in range(0, self.rows, CHUNK_SIZE):
            for c in range(0, self.cols, CHUNK_SIZE):
                cells = tuple(
                    (r + dr, c + dc)
                    for dr in range(CHUNK_SIZE)
                    for dc in range(CHUNK_SIZE)
                )

                chunks.append(Chunk(cells))

                for cr, cc in cells:
                    self.chunk_ids[cr][cc] = chunk_id

                chunk_id += 1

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

        # Both corner cells must always be free.
        self.grid[0][0] = FREE
        self.grid[self.rows - 1][self.cols - 1] = FREE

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

            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                yield nr, nc

    # --------------------------------------------------
    # Check corner connectivity
    # --------------------------------------------------

    def _has_path_to_other_chunk(self, start):
        sr, sc = start

        if self.grid[sr][sc] != FREE:
            return False

        start_chunk = self.chunk_ids[sr][sc]

        visited = [
            [False] * self.cols
            for _ in range(self.rows)
        ]

        queue = deque([start])
        visited[sr][sc] = True

        while queue:
            r, c = queue.popleft()

            # Reached a free cell belonging to another chunk.
            if self.chunk_ids[r][c] != start_chunk:
                return True

            for nr, nc in self._neighbors(r, c):
                if visited[nr][nc]:
                    continue

                if self.grid[nr][nc] != FREE:
                    continue

                visited[nr][nc] = True
                queue.append((nr, nc))

        return False

    def _check_corner_paths(self):
        first_corner = (0, 0)
        last_corner = (self.rows - 1, self.cols - 1)

        return (
            self.grid[0][0] == FREE
            and self.grid[self.rows - 1][self.cols - 1] == FREE
            and self._has_path_to_other_chunk(first_corner)
            and self._has_path_to_other_chunk(last_corner)
        )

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
            if self.grid[r][c] == FREE and not visited[r][c]:
                visited[r][c] = True
                queue.append((r, c))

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

        attempts = self.max_map_attempts * (
            self.max_chunk_retries + 1
        )

        for _ in range(attempts):
            self._randomize_chunks()

            # Check before post-processing.
            if not self._check_corner_paths():
                continue

            self._process_obstacles()

            # Check after post-processing.
            if not self._check_corner_paths():
                continue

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

