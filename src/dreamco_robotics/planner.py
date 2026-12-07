"""Grid-based A* path planning with conservative obstacle and trajectory checks."""
from __future__ import annotations
from dataclasses import dataclass
import heapq
from typing import Iterable
Cell = tuple[int, int]
@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    obstacles: frozenset[Cell] = frozenset()
    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0: raise ValueError("Grid dimensions must be positive")
        if any(not self.in_bounds(cell) for cell in self.obstacles): raise ValueError("Obstacle lies outside the grid")
    def in_bounds(self, cell: Cell) -> bool:
        x, y = cell; return 0 <= x < self.width and 0 <= y < self.height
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
    yield (x + 1, y); yield (x - 1, y); yield (x, y + 1); yield (x, y - 1)
def validate_path(grid: Grid, path: Iterable[Cell]) -> bool:
    cells = tuple(path)
    if not cells or any(not grid.traversable(cell) for cell in cells): return False
    return all(abs(a[0]-b[0]) + abs(a[1]-b[1]) == 1 for a,b in zip(cells,cells[1:]))
def plan_path(grid: Grid, start: Cell, goal: Cell) -> PlanResult:
    if not grid.traversable(start) or not grid.traversable(goal): return PlanResult("BLOCKED_INVALID_ENDPOINT", (), None, False)
    frontier: list[tuple[int,int,Cell]]=[(0,0,start)]; came_from: dict[Cell,Cell|None]={start:None}; costs={start:0}; seq=0
    while frontier:
        _,_,current=heapq.heappop(frontier)
        if current==goal: break
        for nxt in _neighbors(current):
            if not grid.traversable(nxt): continue
            new_cost=costs[current]+1
            if new_cost>=costs.get(nxt,1<<60): continue
            costs[nxt]=new_cost; came_from[nxt]=current; seq+=1
            heuristic=abs(goal[0]-nxt[0])+abs(goal[1]-nxt[1])
            heapq.heappush(frontier,(new_cost+heuristic,seq,nxt))
    if goal not in came_from: return PlanResult("BLOCKED_NO_SAFE_PATH", (), None, False)
    path=[]; cursor: Cell|None=goal
    while cursor is not None: path.append(cursor); cursor=came_from[cursor]
    path.reverse(); safe=validate_path(grid,path)
    return PlanResult("READY_FOR_REVIEW" if safe else "BLOCKED_PATH_VALIDATION",tuple(path),costs[goal],safe)
