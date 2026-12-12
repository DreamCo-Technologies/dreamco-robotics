"""Bounded grid-based A* planning with conservative path validation."""
from __future__ import annotations

from dataclasses import dataclass
import heapq
from typing import Iterable

Cell = tuple[int, int]
MAX_GRID_CELLS = 250_000


def _is_cell(value: object) -> bool:
    return (
        isinstance(value, tuple)
        and len(value) == 2
        and all(type(coordinate) is int for coordinate in value)
    )


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    obstacles: frozenset[Cell] = frozenset()

    def __post_init__(self) -> None:
        if type(self.width) is not int or type(self.height) is not int:
            raise ValueError("Grid dimensions must be integers")
        if self.width <= 0 or self.height <= 0:
            raise ValueError("Grid dimensions must be positive")
        if self.width * self.height > MAX_GRID_CELLS:
            raise ValueError("Grid exceeds the configured cell limit")
        try:
            obstacles = frozenset(self.obstacles)
        except TypeError as exc:
            raise ValueError("Obstacles must be an iterable of grid coordinates") from exc
        for cell in obstacles:
            if not _is_cell(cell):
                raise ValueError("Every obstacle must be an integer (x, y) coordinate")
            if not (0 <= cell[0] < self.width and 0 <= cell[1] < self.height):
                raise ValueError("Obstacle lies outside the grid")
        object.__setattr__(self, "obstacles", obstacles)

    def in_bounds(self, cell: Cell) -> bool:
        return _is_cell(cell) and 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def traversable(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and cell not in self.obstacles


@dataclass(frozen=True)
class PlanResult:
    status: str
    path: tuple[Cell, ...]
    cost: int | None
    collision_free: bool
    requires_human_approval: bool = True
    actuation_performed: bool = False


def _neighbors(cell: Cell) -> Iterable[Cell]:
    x, y = cell
    yield (x + 1, y)
    yield (x - 1, y)
    yield (x, y + 1)
    yield (x, y - 1)


def validate_path(grid: Grid, path: Iterable[Cell]) -> bool:
    if not isinstance(grid, Grid):
        return False
    try:
        cells = tuple(path)
    except TypeError:
        return False
    if not cells or any(not grid.traversable(cell) for cell in cells):
        return False
    return all(
        abs(left[0] - right[0]) + abs(left[1] - right[1]) == 1
        for left, right in zip(cells, cells[1:])
    )


def plan_path(grid: Grid, start: Cell, goal: Cell) -> PlanResult:
    if not isinstance(grid, Grid):
        raise ValueError("A validated Grid is required")
    if not _is_cell(start) or not _is_cell(goal):
        raise ValueError("Start and goal must be integer (x, y) coordinates")
    if not grid.traversable(start) or not grid.traversable(goal):
        return PlanResult("BLOCKED_INVALID_ENDPOINT", (), None, False)

    sequence = 0
    initial_h = abs(goal[0] - start[0]) + abs(goal[1] - start[1])
    frontier: list[tuple[int, int, Cell]] = [(initial_h, sequence, start)]
    came_from: dict[Cell, Cell | None] = {start: None}
    costs = {start: 0}

    while frontier:
        _, _, current = heapq.heappop(frontier)
        if current == goal:
            break
        current_cost = costs[current]
        for neighbor in _neighbors(current):
            if not grid.traversable(neighbor):
                continue
            new_cost = current_cost + 1
            if new_cost >= costs.get(neighbor, 1 << 60):
                continue
            costs[neighbor] = new_cost
            came_from[neighbor] = current
            sequence += 1
            heuristic = abs(goal[0] - neighbor[0]) + abs(goal[1] - neighbor[1])
            heapq.heappush(frontier, (new_cost + heuristic, sequence, neighbor))

    if goal not in came_from:
        return PlanResult("BLOCKED_NO_SAFE_PATH", (), None, False)

    path: list[Cell] = []
    cursor: Cell | None = goal
    while cursor is not None:
        path.append(cursor)
        cursor = came_from[cursor]
    path.reverse()
    safe = validate_path(grid, path)
    return PlanResult(
        "READY_FOR_REVIEW" if safe else "BLOCKED_PATH_VALIDATION",
        tuple(path),
        costs[goal],
        safe,
    )
