"""Shortest path in grid mazes, one answer per maze.

Two searches share one padded grid (a list of small ints, which the
interpreter indexes faster than a bytearray) in which an open cell is 0,
the start is marked 1, the exit 2, and walls and row ends are other
bytes.  Padding rows above and below plus the newline column on the
right mean a neighbour index never leaves the grid and never wraps
to another row, so the inner loops need no bounds checks.

Which search runs depends on the maze.  When walls are sparse the
Manhattan distance is a strong guide, so an A* search runs first; it
gives up after a bounded number of expansions (sparse walls can still
hide a wall with no gap, where A* would scan half the grid) and the
bidirectional search below takes over.  When walls are dense the
bidirectional search runs directly: two breadth-first searches grow
from S and from E, each cell carrying only a mark saying which search
reached it -- no distance array.  At every step the smaller frontier
expands by one level, which is a large win when one side is trapped
in a corridor or a small component.  The first expansion that steps
onto a cell marked by the other search gives the answer: before that
moment the true distance exceeds the sum of the two depths (else a
cell of a shortest path would already carry both marks), and the
contact step exhibits a path of exactly that sum plus one.  If a
frontier runs dry, its component holds no path to the other side.
"""

import os

# Translate '.' to 0 (open), S to 1 and E to 2; '#' and newline stay
# themselves and act as walls.
_TABLE = bytes.maketrans(b".SE", b"\x00\x01\x02")


def astar(grid, stride, start, goal, cap):
    """A* with the Manhattan heuristic, or None if it exceeds cap.

    The heuristic changes by one per move, so a neighbour's f is the
    current f or f + 2.  Two stacks therefore serve as the priority
    queue: one for the current f, one for f + 2.  Popping in this
    order is exact A* order, and the last-in-first-out stack dives
    along equal-f cells toward the exit.
    """
    goal_r, goal_c = divmod(goal, stride)
    start_r, start_c = divmod(start, stride)
    cur = [(start, 0)]
    nxt = []
    expansions = 0
    while cur or nxt:
        if not cur:
            cur, nxt = nxt, []
        cell, g = cur.pop()
        if cell == goal:
            return g
        if grid[cell] == 3:  # already expanded with a shorter g
            continue
        grid[cell] = 3
        expansions += 1
        if expansions > cap:
            return None
        r, c = divmod(cell, stride)
        ng = g + 1
        # A move that drops the heuristic keeps f, so it joins cur;
        # a move that raises it goes to nxt.
        nb = cell - stride
        v = grid[nb]
        if not v or v == 2:
            (cur if r > goal_r else nxt).append((nb, ng))
        nb = cell + stride
        v = grid[nb]
        if not v or v == 2:
            (cur if r < goal_r else nxt).append((nb, ng))
        nb = cell - 1
        v = grid[nb]
        if not v or v == 2:
            (cur if c > goal_c else nxt).append((nb, ng))
        nb = cell + 1
        v = grid[nb]
        if not v or v == 2:
            (cur if c < goal_c else nxt).append((nb, ng))
    return -1


def bidirectional(grid, stride, start, goal):
    """Bidirectional BFS expanding the smaller frontier each level."""
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            mine, other, front = 1, 2, front_a
            depth_a += 1
        else:
            mine, other, front = 2, 1, front_b
            depth_b += 1
        nxt = []
        add = nxt.append
        for cell in front:
            nb = cell - stride
            v = grid[nb]
            if not v:
                grid[nb] = mine
                add(nb)
            elif v == other:
                return depth_a + depth_b
            nb = cell + stride
            v = grid[nb]
            if not v:
                grid[nb] = mine
                add(nb)
            elif v == other:
                return depth_a + depth_b
            nb = cell - 1
            v = grid[nb]
            if not v:
                grid[nb] = mine
                add(nb)
            elif v == other:
                return depth_a + depth_b
            nb = cell + 1
            v = grid[nb]
            if not v:
                grid[nb] = mine
                add(nb)
            elif v == other:
                return depth_a + depth_b
        if mine == 1:
            front_a = nxt
        else:
            front_b = nxt
    return -1


def solve(chunk):
    """Answer for one maze given as bytes, rows joined by newlines."""
    width = chunk.find(b"\n")
    if width < 0:
        width = len(chunk)
    stride = width + 1  # newline column doubles as a wall on the right
    start = chunk.find(b"S")
    goal = chunk.find(b"E")
    manhattan = (abs(start // stride - goal // stride)
                 + abs(start % stride - goal % stride))
    if 35 not in chunk:  # no walls at all
        return manhattan

    # Wall share, exact for small mazes and sampled for large ones
    # (a step of 13 does not alias with the periodic wall patterns
    # of lattices and perfect mazes).
    if len(chunk) <= 16384:
        wall_share = chunk.count(35) / len(chunk)
    else:
        sample = chunk[::13]
        wall_share = sample.count(35) / len(sample)

    pad = b"#" * stride
    grid = bytearray((pad + chunk + b"\n" + pad).translate(_TABLE))
    start += stride
    goal += stride

    if wall_share <= 0.29:
        # Sparse walls: A* usually dives almost straight to the exit.
        # Keep a clean copy of the grid in case it gives up, and cap
        # it at sixteen expansions per Manhattan step so a hidden
        # no-path wall costs only a bounded detour.
        saved = bytearray(grid)
        answer = astar(grid, stride, start, goal,
                       max(12288, 16 * manhattan))
        if answer is not None:
            return answer
        grid = saved
        # A* giving up means the bidirectional search will likely
        # visit much of the grid; a list grid is indexed faster than
        # a bytearray, enough to repay converting a large one.  The
        # same holds for dense-but-not-too-dense mazes below, while
        # very dense mazes usually trap a frontier in a small pocket
        # and never repay the conversion.
        if len(grid) > 50000:
            grid = list(grid)
    elif wall_share <= 0.52 and len(grid) > 50000:
        grid = list(grid)
    return bidirectional(grid, stride, start, goal)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [str(solve(chunk)) for chunk in data.split(b"\n\n")]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
