"""Fastest Python maze shortest-path solver.

Reads the single /input/<id>.in file (mazes separated by one empty
line) and writes one answer per maze to /output/<id>.out: the fewest
4-directional moves from S to E, or -1 when E is unreachable.

Mechanism, chosen per maze by wall density (measured, see README):
- Sparse large mazes: A* with the Manhattan estimate and a bucket
  queue (Dial). Every step changes f = g + h by 0 or +2, so buckets
  indexed by f replace a heap, and LIFO order inside a bucket walks
  straight along an optimal corridor instead of flooding every cell
  with the same f. The estimate is consistent, so the first time E
  leaves its bucket its g is the shortest distance.
- Dense or small mazes: level-synchronous bidirectional BFS that
  always expands the smaller frontier. No meeting after expanding
  levels da and db proves the answer is at least da + db + 1, so the
  first touch of the other side's ball is exact. This also ends at
  once when one side is walled into a small region.

Both searches run on one flat bytearray: the maze bytes with a wall
row above and below. The newline at each row end is itself a barrier,
so left/right moves cannot wrap, and visited marks (1 and 2) are
written into the grid. Open cells are '.', 'S', 'E' (all > 35);
walls '#', newlines and marks are all <= 35, so one comparison
decides whether a neighbour is unvisited and open.
"""

import os


def _grid(chunk):
    nl = chunk.find(b"\n")
    width = len(chunk) if nl < 0 else nl
    stride = width + 1
    wall = b"#" * stride
    grid = bytearray(wall)
    grid += chunk
    grid += b"\n"
    grid += wall
    return grid, stride


def _bidirectional(grid, stride, s, e):
    grid[s] = 1
    grid[e] = 2
    fa = [s]
    fb = [e]
    da = db = 0
    g = grid
    while fa and fb:
        if len(fa) <= len(fb):
            nxt = []
            ap = nxt.append
            da += 1
            for c in fa:
                n = c - 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    return da + db
                n = c + 1
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    return da + db
                n = c - stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    return da + db
                n = c + stride
                v = g[n]
                if v > 35:
                    g[n] = 1
                    ap(n)
                elif v == 2:
                    return da + db
            fa = nxt
        else:
            nxt = []
            ap = nxt.append
            db += 1
            for c in fb:
                n = c - 1
                v = g[n]
                if v > 35:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    return da + db
                n = c + 1
                v = g[n]
                if v > 35:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    return da + db
                n = c - stride
                v = g[n]
                if v > 35:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    return da + db
                n = c + stride
                v = g[n]
                if v > 35:
                    g[n] = 2
                    ap(n)
                elif v == 1:
                    return da + db
            fb = nxt
    return -1


def _astar(grid, stride, s, e):
    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    h0 = abs(sr - er) + abs(sc - ec)
    dist = [-1] * len(grid)
    dist[s] = 0
    buckets = [[] for _ in range(h0 + 2)]
    buckets[h0].append((s, 0))
    cur = h0
    g = grid
    while cur < len(buckets):
        bucket = buckets[cur]
        while bucket:
            c, gc = bucket.pop()
            if gc != dist[c] or g[c] == 1:
                continue
            if c == e:
                return gc
            g[c] = 1
            r, col = divmod(c, stride)
            ng = gc + 1
            dr = r - er
            if dr < 0:
                dr = -dr
            dc = col - ec
            if dc < 0:
                dc = -dc
            n = c - 1
            if g[n] > 35 and (dist[n] < 0 or ng < dist[n]):
                dist[n] = ng
                f = ng + dr + abs(col - 1 - ec)
                if f >= len(buckets):
                    buckets.extend([] for _ in range(f - len(buckets) + 2))
                buckets[f].append((n, ng))
            n = c + 1
            if g[n] > 35 and (dist[n] < 0 or ng < dist[n]):
                dist[n] = ng
                f = ng + dr + abs(col + 1 - ec)
                if f >= len(buckets):
                    buckets.extend([] for _ in range(f - len(buckets) + 2))
                buckets[f].append((n, ng))
            n = c - stride
            if g[n] > 35 and (dist[n] < 0 or ng < dist[n]):
                dist[n] = ng
                f = ng + abs(r - 1 - er) + dc
                if f >= len(buckets):
                    buckets.extend([] for _ in range(f - len(buckets) + 2))
                buckets[f].append((n, ng))
            n = c + stride
            if g[n] > 35 and (dist[n] < 0 or ng < dist[n]):
                dist[n] = ng
                f = ng + abs(r + 1 - er) + dc
                if f >= len(buckets):
                    buckets.extend([] for _ in range(f - len(buckets) + 2))
                buckets[f].append((n, ng))
        cur += 2
    return -1


def solve(chunk):
    grid, stride = _grid(chunk)
    s = grid.find(83)
    e = grid.find(69)
    # Measured crossover: at or below about 38% walls on a large maze
    # the bucket A* wins by 1.5x-30x; denser mazes (perfect mazes,
    # serpentines, walled-off regions) favour bidirectional BFS.
    size = len(chunk)
    if size >= 20000 and chunk.count(35) * 100 <= 38 * size:
        return _astar(grid, stride, s, e)
    return _bidirectional(grid, stride, s, e)


def main():
    names = os.listdir("/input")
    name = names[0]
    case_id = name[:-3] if name.endswith(".in") else name
    with open(os.path.join("/input", name), "rb") as fh:
        data = fh.read()
    answers = []
    for chunk in data.rstrip(b"\n").split(b"\n\n"):
        if chunk:
            answers.append(str(solve(chunk)))
    os.makedirs("/output", exist_ok=True)
    with open(os.path.join("/output", case_id + ".out"), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
