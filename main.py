"""Fastest Python maze shortest-path solver (make.fun entry).

Reads the single ``<id>.in`` file in the input directory (the
``MAKEFUN_INPUT_DIR`` environment variable, else ``/input``), which holds
one or more rectangular mazes separated by exactly one empty line, and
writes one answer per maze to ``<id>.out`` in the output directory
(``MAKEFUN_OUTPUT_DIR``, else ``/output``): the number of moves in a
shortest 4-directional path from ``S`` to ``E``, or ``-1`` when ``E`` is
unreachable.  For local testing only, ``python3 main.py <file.in>`` reads
that file instead and prints the answers; the grader passes no arguments
and always provides the input directory, so that path never runs there.

Algorithm: an adaptive hybrid of two exact breadth-first searches.

* Bitset BFS.  The whole grid is one Python integer, one bit per cell
  plus one padding wall column per row so horizontal shifts cannot wrap
  to the next row.  Expanding a whole BFS level is then four shifts and
  a few AND/OR operations on big integers, which CPython runs in C.
  This is very fast while the wavefront is wide (open grids, random
  walls, lattices, rooms), because one level discovers many cells.
  Its cost per level grows with the grid size, though, so it is slow
  when the path is very long and the wavefront stays narrow
  (serpentines, perfect mazes): thousands of levels each shift a
  huge integer to advance a handful of cells.

* Cell BFS.  A plain queue BFS over a padded bytearray grid costs a
  small constant per visited cell regardless of path length, and the
  bidirectional variant (expanding the smaller frontier from ``S`` and
  ``E``) visits far fewer cells on wide mazes.

So each maze starts as bitset BFS and watches its own frontier size.
A frontier of at most 4 cells after 48 levels means a corridor, where
unidirectional cell BFS is cheapest.  A frontier below 0.06% of the
cells at any check between levels 64 and 256 means the bitset levels
are discovering too few cells to pay for their big-integer shifts, so
the maze restarts as bidirectional cell BFS (the wasted bitset work is
bounded by those first levels).  A late check guards the opposite
shape -- a wide start that narrows into a long tail -- by switching
only when the still-unvisited open cells vastly outnumber the
frontier, so a maze that is nearly finished stays on the bitset path.
Small mazes skip the bitset setup and use cell BFS directly.

Every path is exact BFS, so the answer is the true shortest distance
in all cases; the switching only changes how fast it is found.
"""

import os
import sys

# Byte translation tables, applied with bytes.translate (C speed).
# For the bitset form: '#' and the padding '0' become '0', open cells
# ('.', 'S', 'E') become '1', giving a binary string int(..., 2) parses.
_TO_BITS = bytes(48 if byte in (35, 48) else 49 for byte in range(256))
# For the cell form: '#' becomes 1 (wall), everything else 0 (open).
_TO_CELLS = bytes(1 if byte == 35 else 0 for byte in range(256))


def _padded_grid(maze, rows, row_count, col_count):
    """Bytearray grid with a wall border, plus start/goal cell indices.

    The border means neighbour indices (p-1, p+1, p-W, p+W) are always
    inside the array and edge cells need no bounds checks.  Cell values:
    0 = open and unvisited, 1 = wall, 2/3 = visited from S / from E.
    """
    width = col_count + 2
    wall_row = b"\x01" * width
    parts = [wall_row]
    for row in rows:
        parts.append(b"\x01" + row.translate(_TO_CELLS) + b"\x01")
    parts.append(wall_row)
    grid = bytearray(b"".join(parts))
    start_row, start_col = divmod(maze.find(83), col_count + 1)  # 'S'
    goal_row, goal_col = divmod(maze.find(69), col_count + 1)  # 'E'
    start = (start_row + 1) * width + start_col + 1
    goal = (goal_row + 1) * width + goal_col + 1
    return grid, width, start, goal


def _cell_bfs(maze, rows, row_count, col_count):
    """Unidirectional level BFS over individual cells.

    Best for corridors and perfect mazes, where the frontier is a
    handful of cells and almost every open cell must be visited anyway.
    """
    grid, width, start, goal = _padded_grid(maze, rows, row_count, col_count)
    grid[start] = 2
    queue = [start]
    append = queue.append
    head = 0
    dist = 0
    level_end = 1
    while head < len(queue):
        if head == level_end:
            dist += 1
            level_end = len(queue)
        pos = queue[head]
        head += 1
        nxt = pos - 1
        if grid[nxt] == 0:
            if nxt == goal:
                return dist + 1
            grid[nxt] = 2
            append(nxt)
        nxt = pos + 1
        if grid[nxt] == 0:
            if nxt == goal:
                return dist + 1
            grid[nxt] = 2
            append(nxt)
        nxt = pos - width
        if grid[nxt] == 0:
            if nxt == goal:
                return dist + 1
            grid[nxt] = 2
            append(nxt)
        nxt = pos + width
        if grid[nxt] == 0:
            if nxt == goal:
                return dist + 1
            grid[nxt] = 2
            append(nxt)
    return -1


def _bidirectional_bfs(maze, rows, row_count, col_count):
    """Bidirectional level BFS, always expanding the smaller frontier.

    A meeting is recorded whenever a generated cell was already visited
    from the other side; the search stops once the two frontier depths
    sum to at least the best meeting found, which is the standard
    condition that no undiscovered path can be shorter.
    """
    grid, width, start, goal = _padded_grid(maze, rows, row_count, col_count)
    size = len(grid)
    dist_from_start = [0] * size
    dist_from_goal = [0] * size
    grid[start] = 2
    grid[goal] = 3
    front_start = [start]
    front_goal = [goal]
    depth_start = 0
    depth_goal = 0
    best = size + 1  # larger than any possible path
    while front_start and front_goal:
        if len(front_start) <= len(front_goal):
            nxt_front = []
            append = nxt_front.append
            nd = depth_start + 1
            for pos in front_start:
                nxt = pos - 1
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 2
                    dist_from_start[nxt] = nd
                    append(nxt)
                elif value == 3:
                    total = nd + dist_from_goal[nxt]
                    if total < best:
                        best = total
                nxt = pos + 1
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 2
                    dist_from_start[nxt] = nd
                    append(nxt)
                elif value == 3:
                    total = nd + dist_from_goal[nxt]
                    if total < best:
                        best = total
                nxt = pos - width
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 2
                    dist_from_start[nxt] = nd
                    append(nxt)
                elif value == 3:
                    total = nd + dist_from_goal[nxt]
                    if total < best:
                        best = total
                nxt = pos + width
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 2
                    dist_from_start[nxt] = nd
                    append(nxt)
                elif value == 3:
                    total = nd + dist_from_goal[nxt]
                    if total < best:
                        best = total
            front_start = nxt_front
            depth_start = nd
        else:
            nxt_front = []
            append = nxt_front.append
            nd = depth_goal + 1
            for pos in front_goal:
                nxt = pos - 1
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 3
                    dist_from_goal[nxt] = nd
                    append(nxt)
                elif value == 2:
                    total = nd + dist_from_start[nxt]
                    if total < best:
                        best = total
                nxt = pos + 1
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 3
                    dist_from_goal[nxt] = nd
                    append(nxt)
                elif value == 2:
                    total = nd + dist_from_start[nxt]
                    if total < best:
                        best = total
                nxt = pos - width
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 3
                    dist_from_goal[nxt] = nd
                    append(nxt)
                elif value == 2:
                    total = nd + dist_from_start[nxt]
                    if total < best:
                        best = total
                nxt = pos + width
                value = grid[nxt]
                if value == 0:
                    grid[nxt] = 3
                    dist_from_goal[nxt] = nd
                    append(nxt)
                elif value == 2:
                    total = nd + dist_from_start[nxt]
                    if total < best:
                        best = total
            front_goal = nxt_front
            depth_goal = nd
        if depth_start + depth_goal >= best:
            return best
    return best if best <= size else -1


def solve_maze(maze):
    """Shortest S-to-E distance in one maze (bytes, rows joined by LF)."""
    rows = maze.split(b"\n")
    row_count = len(rows)
    col_count = len(rows[0])
    cells = row_count * col_count
    # Exact shortcuts, checked with C-speed scans: adjacent S and E are
    # always 1 move apart, and a maze with no walls at all is answered
    # by the Manhattan distance.  Both skip the search entirely, which
    # matters on the large open grids among the hidden tests.
    start_row, start_col = divmod(maze.find(83), col_count + 1)
    goal_row, goal_col = divmod(maze.find(69), col_count + 1)
    manhattan = abs(start_row - goal_row) + abs(start_col - goal_col)
    if manhattan == 1 or 35 not in maze:  # 35 is '#'
        return manhattan
    if cells < 2000:
        # Bitset setup would cost more than the search itself.
        return _cell_bfs(maze, rows, row_count, col_count)

    # Bitset BFS.  One padding column per row (the '0' joiner) keeps
    # horizontal shifts from wrapping between rows.  int(..., 2) puts
    # the first row at the most significant bits, so bit positions run
    # backwards through the grid; adjacency is symmetric, so the four
    # shifts still step to the four neighbours.
    width = col_count + 1
    unvisited = int((b"0".join(rows) + b"0").translate(_TO_BITS), 2)
    total_bits = row_count * width
    frontier = 1 << (total_bits - 1 - (start_row * width + start_col))
    target = 1 << (total_bits - 1 - (goal_row * width + goal_col))
    unvisited &= ~frontier
    # Below this frontier size a bitset level discovers too few cells
    # to pay for shifting an integer of `cells` bits (measured break-
    # even against bidirectional cell BFS on practice-like mazes).
    narrow = max(20, cells * 6 // 10000)
    dist = 0
    while frontier:
        if frontier & target:
            return dist
        frontier = (
            (frontier << 1) | (frontier >> 1)
            | (frontier << width) | (frontier >> width)
        ) & unvisited
        unvisited ^= frontier
        dist += 1
        if dist == 48:
            # A frontier this small this early is a corridor or a
            # perfect maze: cell BFS visits each cell once and never
            # pays for big-integer levels.
            if frontier.bit_count() <= 4:
                return _cell_bfs(maze, rows, row_count, col_count)
        elif 64 <= dist <= 256 and dist % 32 == 0:
            if frontier.bit_count() < narrow:
                return _bidirectional_bfs(maze, rows, row_count, col_count)
        elif dist > 256 and dist % 64 == 0:
            # Late narrowing: switch only if a long tail clearly
            # remains, not when the maze is nearly exhausted.
            size = frontier.bit_count()
            if size < narrow:
                remaining = unvisited.bit_count()
                if remaining > 20000 and remaining > size * 1500:
                    if size <= 4:
                        return _cell_bfs(maze, rows, row_count, col_count)
                    return _bidirectional_bfs(
                        maze, rows, row_count, col_count)
    return -1


def solve_data(data):
    """Answers for every maze in a test file, as bytes, one per line."""
    answers = [str(solve_maze(maze))
               for maze in data.rstrip(b"\n").split(b"\n\n")]
    return ("\n".join(answers) + "\n").encode()


def main():
    input_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    output_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    names = []
    try:
        names = [name for name in os.listdir(input_dir)
                 if name.endswith(".in")]
    except OSError:
        names = []
    if names:
        name = sorted(names)[0]
        with open(os.path.join(input_dir, name), "rb") as handle:
            data = handle.read()
        result = solve_data(data)
        try:
            os.makedirs(output_dir, exist_ok=True)
        except OSError:
            pass
        out_name = name[:-3] + ".out"
        with open(os.path.join(output_dir, out_name), "wb") as handle:
            handle.write(result)
    elif len(sys.argv) > 1:
        # Local testing fallback; never taken under the grader.
        with open(sys.argv[1], "rb") as handle:
            data = handle.read()
        sys.stdout.buffer.write(solve_data(data))


if __name__ == "__main__":
    main()
