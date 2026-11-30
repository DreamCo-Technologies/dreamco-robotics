from heapq import heappop, heappush

def astar(width, height, start, goal, obstacles=()):
    """Plan a four-connected grid path. Pure simulation; sends no actuator commands."""
    if width <= 0 or height <= 0:
        raise ValueError("grid dimensions must be positive")
    blocked = set(obstacles)
    def valid(cell):
        x, y = cell
        return 0 <= x < width and 0 <= y < height and cell not in blocked
    if not valid(start) or not valid(goal):
        return None
    frontier = [(abs(start[0]-goal[0])+abs(start[1]-goal[1]), 0, start)]
    came_from = {}
    cost = {start: 0}
    while frontier:
        _, current_cost, current = heappop(frontier)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return list(reversed(path))
        if current_cost != cost[current]:
            continue
        x, y = current
        for neighbor in ((x+1,y),(x,y+1),(x-1,y),(x,y-1)):
            if not valid(neighbor):
                continue
            next_cost = current_cost + 1
            if next_cost < cost.get(neighbor, float("inf")):
                cost[neighbor] = next_cost
                came_from[neighbor] = current
                heuristic = abs(neighbor[0]-goal[0])+abs(neighbor[1]-goal[1])
                heappush(frontier, (next_cost+heuristic, next_cost, neighbor))
    return None
