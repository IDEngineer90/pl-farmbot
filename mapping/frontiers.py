"""Pure Python exploration planning on the Pi. No ROS, motors or GPU."""

from collections import deque
import math


def distances(mask, start):
    x, y = start
    h, w = len(mask), len(mask[0])
    if not (0 <= x < w and 0 <= y < h and mask[y][x]):
        raise ValueError("origin or home outside known traversable area")
    result = {(x, y): 0}
    todo = deque(result)
    while todo:
        x, y = todo.popleft()
        for p in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            a, b = p
            if 0 <= a < w and 0 <= b < h and mask[b][a] and p not in result:
                result[p] = result[x, y] + 1
                todo.append(p)
    return result


def rank(snapshot):
    """Rank observation poses facing unknown cells. Never enter unknown space."""
    mask = snapshot["safe"]
    grid = snapshot["cells"]
    h, w = len(grid), len(grid[0])
    res = snapshot["resolution_m"]
    ox, oy = snapshot["origin_m"]
    start = tuple(snapshot["start"])
    home = tuple(snapshot["home"])
    reach = distances(mask, start)
    if home not in reach:
        raise ValueError("no known route home")
    back = distances(mask, home)
    # Prefix sums of unknown counts and their first moments give an
    # inexpensive information gain estimate and a candidate viewing yaw.
    tables = []
    for axis in (None, 0, 1):
        tab = [[0] * (w + 1)]
        for y, row in enumerate(grid):
            running = 0
            out = [0]
            for x, v in enumerate(row):
                if v == -1:
                    running += 1 if axis is None else (x, y)[axis]
                out.append(tab[-1][x + 1] + running)
            tab.append(out)
        tables.append(tab)
    radius = math.ceil(snapshot["radius"] / res) + 3
    history = snapshot["history"]
    spacing = max(0.5, 2 * res)
    bins = {(math.floor(x / spacing), math.floor(y / spacing)) for x, y in history}
    best = {}
    for (x, y), steps in reach.items():
        d = steps * res
        if d < max(res, 0.15) or d > snapshot["range_m"]:
            continue
        a, b = max(0, x - radius), max(0, y - radius)
        c, e = min(w, x + radius + 1), min(h, y + radius + 1)
        gain, sx, sy = [t[e][c] - t[b][c] - t[e][a] + t[b][a] for t in tables]
        if not gain:
            continue
        px, py = ox + (x + 0.5) * res, oy + (y + 0.5) * res
        key = (math.floor(px / spacing), math.floor(py / spacing))
        if key in bins or any(math.hypot(px - u, py - v) < spacing for u, v in history):
            continue
        yaw = math.degrees(math.atan2(sy / gain - y, sx / gain - x))
        return_m = back[x, y] * res
        score = gain * res**2 / (1 + d + 0.25 * return_m)
        if key not in best or score > best[key]["score"]:
            best[key] = dict(
                cell=[x, y],
                yaw_deg=yaw,
                unknown_cells=gain,
                score=score,
                path_m=d,
                return_m=return_m,
            )
    return sorted(best.values(), key=lambda v: -v["score"])[:20]
