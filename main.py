import os

# Hybrid maze shortest-path solver.
#  - Bucket A* "dive": f = g + manhattan only ever takes values
#    manhattan, manhattan+2, manhattan+4, ... because every step changes
#    g by 1 and the heuristic by 1.  Two buckets (current f, f+2) are
#    enough.  Inside a bucket a stack (DFS order) dives toward E, so a
#    monotone path is found after exploring little more than the path.
#    A cell first reached by an "away" step (f+2) is tentative: a later
#    "toward" step from the current bucket reaches it with f, which is
#    2 less, so it is upgraded into the current bucket.
#  - If the dive wanders (many expansions, f far above manhattan), abort
#    and restart with bidirectional BFS, which is better for rooms,
#    split/no-path and random-wall mazes where E's region may be tiny.
#  - Dense large mazes (perfect mazes, serpentines) go straight to
#    bidirectional BFS, or plain queue BFS for wide serpentine
#    corridors (long horizontal open runs), where level-by-level
#    bidirectional frontiers stay tiny and overhead dominates.
# The grid is padded with a wall column on the right and wall rows top
# and bottom (stride C+1), so neighbour steps never wrap and need no
# bounds checks.

TW = bytes(35 if i == 35 else 1 for i in range(256))   # wall=35, open=1
TM = bytes(0 if i == 35 else 255 for i in range(256))  # wall=0, open=255


def astar(data, W, s, e, sr, sc, er, ec, man):
    grid = bytearray(data.translate(TW))
    grid[s] = 3
    cur = [s]
    nxt = []
    f = man
    er1 = er + 1
    pops = 0
    while cur:
        ca = cur.append
        na = nxt.append
        while cur:
            i = cur.pop()
            if i == e:
                return f
            if grid[i] == 35:
                continue
            grid[i] = 35
            pops += 1
            if pops > 18000 and f - man > 18 and not pops & 8191:
                return None
            r, c = divmod(i, W)
            nb = i + 1
            v = grid[nb]
            if v == 1:
                if nb == e:
                    if c < ec:
                        return f
                    na(nb)
                elif c < ec:
                    grid[nb] = 3
                    ca(nb)
                else:
                    grid[nb] = 2
                    na(nb)
            elif v == 2 and c < ec:
                grid[nb] = 3
                ca(nb)
            nb = i - 1
            v = grid[nb]
            if v == 1:
                if nb == e:
                    if c > ec:
                        return f
                    na(nb)
                elif c > ec:
                    grid[nb] = 3
                    ca(nb)
                else:
                    grid[nb] = 2
                    na(nb)
            elif v == 2 and c > ec:
                grid[nb] = 3
                ca(nb)
            nb = i + W
            v = grid[nb]
            if v == 1:
                if nb == e:
                    if r < er1:
                        return f
                    na(nb)
                elif r < er1:
                    grid[nb] = 3
                    ca(nb)
                else:
                    grid[nb] = 2
                    na(nb)
            elif v == 2 and r < er1:
                grid[nb] = 3
                ca(nb)
            nb = i - W
            v = grid[nb]
            if v == 1:
                if nb == e:
                    if r > er1:
                        return f
                    na(nb)
                elif r > er1:
                    grid[nb] = 3
                    ca(nb)
                else:
                    grid[nb] = 2
                    na(nb)
            elif v == 2 and r > er1:
                grid[nb] = 3
                ca(nb)
        cur, nxt = nxt, []
        f += 2
    return -1


def bidir(data, W, s, e):
    # mark: wall 0, unvisited 255, A-side 1000+depth, B-side -(1000+depth)
    mark = list(data.translate(TM))
    mark[s] = 1000
    mark[e] = -1000
    qa = [s]
    qb = [e]
    ha = hb = 0
    ea = eb = 1
    da = db = 0
    best = 1 << 30
    apa = qa.append
    apb = qb.append
    while ha < len(qa) and hb < len(qb):
        if da + db + 1 >= best:
            break
        if ea - ha <= eb - hb:
            da += 1
            nd = 1000 + da
            end = ea
            while ha < end:
                i = qa[ha]
                ha += 1
                nb = i + 1
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apa(nb)
                elif v < 0:
                    t = da - v - 1000
                    if t < best:
                        best = t
                nb = i - 1
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apa(nb)
                elif v < 0:
                    t = da - v - 1000
                    if t < best:
                        best = t
                nb = i + W
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apa(nb)
                elif v < 0:
                    t = da - v - 1000
                    if t < best:
                        best = t
                nb = i - W
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apa(nb)
                elif v < 0:
                    t = da - v - 1000
                    if t < best:
                        best = t
            ea = len(qa)
        else:
            db += 1
            nd = -(1000 + db)
            end = eb
            while hb < end:
                i = qb[hb]
                hb += 1
                nb = i + 1
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apb(nb)
                elif v > 255:
                    t = db + v - 1000
                    if t < best:
                        best = t
                nb = i - 1
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apb(nb)
                elif v > 255:
                    t = db + v - 1000
                    if t < best:
                        best = t
                nb = i + W
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apb(nb)
                elif v > 255:
                    t = db + v - 1000
                    if t < best:
                        best = t
                nb = i - W
                v = mark[nb]
                if v == 255:
                    mark[nb] = nd
                    apb(nb)
                elif v > 255:
                    t = db + v - 1000
                    if t < best:
                        best = t
            eb = len(qb)
    return best if best < (1 << 30) else -1


def bfs(data, W, s, e):
    grid = bytearray(data)
    grid[s] = 35
    q = [s]
    ap = q.append
    head = 0
    d = 0
    level_end = 1
    while head < len(q):
        if head == level_end:
            d += 1
            level_end = len(q)
        i = q[head]
        head += 1
        nb = i + 1
        if grid[nb] != 35:
            if nb == e:
                return d + 1
            grid[nb] = 35
            ap(nb)
        nb = i - 1
        if grid[nb] != 35:
            if nb == e:
                return d + 1
            grid[nb] = 35
            ap(nb)
        nb = i + W
        if grid[nb] != 35:
            if nb == e:
                return d + 1
            grid[nb] = 35
            ap(nb)
        nb = i - W
        if grid[nb] != 35:
            if nb == e:
                return d + 1
            grid[nb] = 35
            ap(nb)
    return -1


def solve(maze):
    nl = maze.find(10)
    C = len(maze) if nl < 0 else nl
    R = (len(maze) + 1) // (C + 1)
    sr, sc = divmod(maze.find(83), C + 1)
    er, ec = divmod(maze.find(69), C + 1)
    man = abs(sr - er) + abs(sc - ec)
    if man == 1:
        return 1
    walls = maze.count(35)
    if walls == 0:
        return man
    W = C + 1
    pad = b'#' * W
    data = pad + b'#'.join(maze.split(b'\n')) + b'#' + pad
    s = (sr + 1) * W + sc
    e = (er + 1) * W + ec
    if (data[s-1] == 35 and data[s+1] == 35 and data[s-W] == 35
            and data[s+W] == 35):
        return -1
    if (data[e-1] == 35 and data[e+1] == 35 and data[e-W] == 35
            and data[e+W] == 35):
        return -1
    cells = R * C
    if walls * 100 >= 44 * cells and cells > 60000:
        if maze.count(b'.....') * 100 > 6 * cells:
            return bfs(data, W, s, e)
        return bidir(data, W, s, e)
    ans = astar(data, W, s, e, sr, sc, er, ec, man)
    if ans is None:
        return bidir(data, W, s, e)
    return ans


def main():
    in_dir = os.environ.get('MAKEFUN_INPUT_DIR', '/input')
    out_dir = os.environ.get('MAKEFUN_OUTPUT_DIR', '/output')
    try:
        names = os.listdir(in_dir)
    except OSError:
        names = []
    if names:
        name = names[0]
        with open(os.path.join(in_dir, name), 'rb') as fh:
            data = fh.read()
    else:
        import sys
        data = sys.stdin.buffer.read()
        name = None
    answers = [str(solve(m)) for m in data.rstrip(b'\n').split(b'\n\n')]
    out = ('\n'.join(answers) + '\n').encode()
    if name is not None:
        stem = os.path.basename(name[:-3] if name.endswith('.in') else name)
        with open(os.path.join(os.environ.get('MAKEFUN_OUTPUT_DIR', '/output'), stem) + '.out', 'wb') as fh:
            fh.write(out)
    else:
        import sys
        sys.stdout.buffer.write(out)


main()
