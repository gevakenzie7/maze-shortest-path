# Maze Shortest Path — density-switched bucket A* / bidirectional BFS

Entry for the make.fun bounty "Fastest Python 3.13 Maze Shortest-Path
Solver" ($2.01, 3 paid places, deadline 21 Dec 2026 14:00 UTC).
Free entry.

[![make.fun bounty](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/gevakenzie7/maze-shortest-path/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/gevakenzie7/maze-shortest-path/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Mechanism: one flat bytearray per maze (wall row above and below, the
row-end newlines act as side barriers, visited marks written into the
grid, one comparison per neighbour). Sparse large mazes (at most 38%
walls) run A* with the Manhattan estimate over a bucket queue — every
step changes f = g + h by 0 or +2, so f-indexed buckets replace a
heap, and LIFO order inside a bucket walks an optimal corridor
instead of flooding equal-f cells. Dense or small mazes run
level-synchronous bidirectional BFS expanding the smaller frontier,
which ends at once when one side is walled into a small region.

Evidence (build machine, Python 3.12): 500 small fuzz mazes and large
sparse mazes match a reference BFS exactly. Timings on 360k-cell
mazes: open grid A* 4.9 ms vs bidirectional 147 ms; lattice 4.9 vs
109 ms; 15% random walls 34 vs 123 ms; perfect maze bidirectional
15 ms vs A* 30 ms; serpentine 106 vs 250 ms. The kit's reference BFS
took 1.75 s CPU over the hidden tests on a grader-like machine, its
bidirectional variant 1.62 s.
