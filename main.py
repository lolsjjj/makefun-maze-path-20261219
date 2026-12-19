# Author: lolsjjj — hybrid packed-bitset / bidirectional-BFS maze solver.
import os

# Translation tables, built once.  BFS: wall/newline -> 1, open/S/E -> 0.
# Bitset: wall/newline -> '0', open/S/E -> '1', so int(table_bytes, 2)
# is a packed 1-bit-per-cell open mask (first cell = most significant
# bit, so cell i is bit N-1-i; expansion is symmetric, so the reversed
# order does not matter, and newline 0-bits stop row wrap).
_BFS_TABLE = bytes(1 if i in (35, 10) else 0 for i in range(256))
_BIT_TABLE = bytes(48 if i in (35, 10) else 49 for i in range(256))


def _bitset(chunk, stride, s, e, manhattan):
    """Level-by-level frontier expansion over a packed bitset.

    One level is a handful of C-speed big-int ops on N/8 bytes, which
    beats per-cell Python BFS when the path length stays near the
    Manhattan distance (open / lightly walled / lattice / room grids).
    Returns the distance, -1 if unreachable, or None to fall back to
    bidirectional BFS when the maze turns out to be a long corridor:
    either the level count runs well past the Manhattan distance, or
    the frontier stays tiny (a narrow corridor, where per-cell BFS is
    cheaper per level than whole-grid int ops).  Both aborts bound the
    wasted work to a small fraction of a BFS run.
    """
    n = len(chunk)
    bits = chunk.translate(_BIT_TABLE)
    # Orient the mask so S is a low bit: the frontier int then grows
    # from small instead of starting at full grid size, halving the
    # average big-int width over the run.  Expansion is symmetric, so
    # either orientation (cell i = bit i, or bit n-1-i) is correct.
    if s * 2 < n:
        remaining = int(bits[::-1], 2)
        frontier = 1 << s
        target = 1 << e
    else:
        remaining = int(bits, 2)
        frontier = 1 << (n - 1 - s)
        target = 1 << (n - 1 - e)
    remaining ^= frontier
    cap = manhattan + max(96, manhattan // 3)
    dist = 0
    while frontier:
        if dist >= manhattan and frontier & target:
            return dist
        if dist >= cap:
            return None
        if 128 <= dist <= 384 and dist & 63 == 0 and frontier.bit_count() < 48:
            return None
        frontier = (
            (frontier << 1) | (frontier >> 1)
            | (frontier << stride) | (frontier >> stride)
        ) & remaining
        remaining ^= frontier
        dist += 1
    return -1


def _bibfs(chunk, stride, s, e):
    """Bidirectional BFS expanding the smaller frontier one level at a
    time.  Two visited arrays (one per side) with walls marked 1 in
    both: expanding side A, a neighbour with va[m] == 1 is a wall or
    already A's (one check rejects the common case); va[m] == 0 with
    vb[m] == 1 is a B cell, i.e. the frontiers meet.  The first meeting
    gives dist_a + dist_b + 1: any meeting cell must lie exactly on the
    other frontier, otherwise the two visited balls would already
    overlap along a shortest path.  A wall border row is padded above
    and below so up/down moves need no bounds checks; newline lanes
    block left/right wrap.
    """
    base = chunk.translate(_BFS_TABLE)
    pad = b"\x01" * stride
    va = bytearray(pad)
    va.extend(base)
    va.extend(pad)
    vb = bytearray(va)
    s += stride
    e += stride
    va[s] = 1
    vb[e] = 1
    front_a = [s]
    front_b = [e]
    dist_a = 0
    dist_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            nxt = []
            append = nxt.append
            nd = dist_a + dist_b + 1
            for cell in front_a:
                m = cell - 1
                if not va[m]:
                    if vb[m]:
                        return nd
                    va[m] = 1
                    append(m)
                m = cell + 1
                if not va[m]:
                    if vb[m]:
                        return nd
                    va[m] = 1
                    append(m)
                m = cell - stride
                if not va[m]:
                    if vb[m]:
                        return nd
                    va[m] = 1
                    append(m)
                m = cell + stride
                if not va[m]:
                    if vb[m]:
                        return nd
                    va[m] = 1
                    append(m)
            front_a = nxt
            dist_a += 1
        else:
            nxt = []
            append = nxt.append
            nd = dist_a + dist_b + 1
            for cell in front_b:
                m = cell - 1
                if not vb[m]:
                    if va[m]:
                        return nd
                    vb[m] = 1
                    append(m)
                m = cell + 1
                if not vb[m]:
                    if va[m]:
                        return nd
                    vb[m] = 1
                    append(m)
                m = cell - stride
                if not vb[m]:
                    if va[m]:
                        return nd
                    vb[m] = 1
                    append(m)
                m = cell + stride
                if not vb[m]:
                    if va[m]:
                        return nd
                    vb[m] = 1
                    append(m)
            front_b = nxt
            dist_b += 1
    return -1


def solve_maze(chunk):
    # A leading newline blocks left of the first cell; ensure a trailing
    # newline blocks right of the last cell.  Interior newlines block
    # row wrap.  Stride includes the newline.
    if not chunk.endswith(b"\n"):
        chunk += b"\n"
    chunk = b"\n" + chunk
    stride = chunk.find(b"\n", 1)  # first row starts at 1: width + 1
    s = chunk.find(83)  # 'S'
    e = chunk.find(69)  # 'E'
    sr, sc = divmod(s - 1, stride)
    er, ec = divmod(e - 1, stride)
    manhattan = abs(sr - er) + abs(sc - ec)
    if manhattan == 1:
        return 1
    n = len(chunk)
    # Bitset only for sizeable, fairly open mazes whose Manhattan
    # distance is not huge relative to the grid; _bitset itself aborts
    # to BFS for long corridors.  Dense/perfect mazes go straight to
    # bidirectional BFS, whose smaller-frontier rule also empties an
    # enclosed side quickly on no-path mazes.
    if n > 1024 and manhattan * n < 420_000_000 and chunk.count(35) * 20 < n * 7:
        ans = _bitset(chunk, stride, s, e, manhattan)
        if ans is not None:
            return ans
    return _bibfs(chunk, stride, s, e)


def main():
    try:
        names = os.listdir("/input")
    except OSError:
        names = []
    if names:
        name = names[0]
        with open("/input/" + name, "rb") as f:
            data = f.read()
        out_path = "/output/" + name[:-3] + ".out" if name.endswith(".in") else "/output/" + name + ".out"
    else:
        # Local fallback (not used by the grader): stdin -> stdout.
        import sys
        data = sys.stdin.buffer.read()
        out_path = None
    answers = [str(solve_maze(chunk)) for chunk in data.split(b"\n\n") if chunk]
    text = "\n".join(answers) + "\n"
    if out_path is None:
        import sys
        sys.stdout.write(text)
    else:
        with open(out_path, "w") as f:
            f.write(text)


if __name__ == "__main__":
    main()
