import os

WALLTAB = bytes(49 if i == 35 else 48 for i in range(256))
OPENTAB = bytes(49 if i in (46, 83, 69) else 48 for i in range(256))


def plain_grid(g, W, s, e):
    """Level BFS on a list-of-ints padded grid; visited cells become walls."""
    g[s] = 35
    g[e] = 46
    frontier = [s]
    d = 0
    while frontier:
        if e in frontier:
            return d
        d += 1
        nxt = []
        ap = nxt.append
        for p in frontier:
            n = p - 1
            if g[n] == 46:
                g[n] = 35
                ap(n)
            n = p + 1
            if g[n] == 46:
                g[n] = 35
                ap(n)
            n = p - W
            if g[n] == 46:
                g[n] = 35
                ap(n)
            n = p + W
            if g[n] == 46:
                g[n] = 35
                ap(n)
        frontier = nxt
    return -1


def bfs_continue(g, W, ep, cur, nxt, F, er, ec):
    """Continue exact search from a Dial A* frontier with plain BFS levels.

    Cells already closed by Dial stay blocked: every path leaving the closed
    region crosses a frontier cell that Dial pushed, with g no larger than
    that path. Frontier cells are bucketed by their g = f - h; once the
    level passes every initial g, plain level BFS takes over.
    """
    dist = [-1] * len(g)
    buckets = [[] for _ in range(F + 3)]
    max_init = -1
    for stack, f in ((cur, F), (nxt, F + 2)):
        for p in stack:
            if g[p] == 35:
                continue
            q, c = divmod(p, W)
            gg = f - (abs(q - 1 - er) + abs(c - ec))
            if dist[p] < 0 or gg < dist[p]:
                dist[p] = gg
                if gg > max_init:
                    max_init = gg
                while gg >= len(buckets):
                    buckets.append([])
                buckets[gg].append(p)
    if max_init < 0:
        return -1
    d = 0
    while d <= max_init:
        frontier = buckets[d] if d < len(buckets) else []
        if frontier:
            if d + 1 >= len(buckets):
                buckets.append([])
            nxtl = buckets[d + 1]
            ap = nxtl.append
            for p in frontier:
                if dist[p] != d or g[p] == 35:
                    continue
                if p == ep:
                    return d
                g[p] = 35
                d1 = d + 1
                n = p - 1
                if g[n] > 35 and (dist[n] < 0 or d1 < dist[n]):
                    dist[n] = d1
                    ap(n)
                n = p + 1
                if g[n] > 35 and (dist[n] < 0 or d1 < dist[n]):
                    dist[n] = d1
                    ap(n)
                n = p - W
                if g[n] > 35 and (dist[n] < 0 or d1 < dist[n]):
                    dist[n] = d1
                    ap(n)
                n = p + W
                if g[n] > 35 and (dist[n] < 0 or d1 < dist[n]):
                    dist[n] = d1
                    ap(n)
        d += 1
    if d >= len(buckets):
        return -1
    frontier = []
    for p in buckets[d]:
        if dist[p] == d and g[p] != 35:
            g[p] = 35
            frontier.append(p)
    if ep in frontier:
        return d
    if g[ep] != 35:
        g[ep] = 46
    while frontier:
        d += 1
        nxtl = []
        ap = nxtl.append
        for p in frontier:
            n = p - 1
            if g[n] == 46:
                g[n] = 35
                ap(n)
            n = p + 1
            if g[n] == 46:
                g[n] = 35
                ap(n)
            n = p - W
            if g[n] == 46:
                g[n] = 35
                ap(n)
            n = p + W
            if g[n] == 46:
                g[n] = 35
                ap(n)
        if ep in nxtl:
            return d
        frontier = nxtl
    return -1


def solve(block):
    nl = block.find(b'\n')
    C = nl if nl >= 0 else len(block)
    W = C + 1
    s = block.find(b'S')
    e = block.find(b'E')
    sr, sc = divmod(s, W)
    er, ec = divmod(e, W)
    manh = abs(er - sr) + abs(ec - sc)
    if block.find(35) < 0:
        return manh
    R = (len(block) + 1) // W
    if R == 1 or C == 1:
        lo, hi = (s, e) if s < e else (e, s)
        return -1 if block.find(35, lo, hi) >= 0 else manh
    if len(block) > 20000:
        # Estimate wall density from three slices: counting every wall in
        # a dense maze costs milliseconds, and the gates below are only
        # heuristics -- every route they pick is exact.
        step = len(block) // 16
        sample = b''.join(block[i * step + 997:i * step + 1509] for i in range(16))
        est = sample.count(35) * len(block) // len(sample)
    else:
        est = block.count(35)
    if est * 100 > len(block) * 53 and est > 1000:
        # Dense walls: the start component is usually tiny; a bytearray
        # grid avoids paying list conversion for a handful of cells.
        g = bytearray(b'#' * W + block + b'\n' + b'#' * W)
        return plain_grid(g, W, s + W, e + W)
    if len(block) > 20000:
        if est < 3 * manh:
            walls = block.count(35)
            # Sparse but connected walls are a barrier (line, staircase,
            # diagonal, rectangle): plain BFS explores only the start
            # component. Sparse isolated walls (open grids) go to Dial.
            mask = int(block.translate(WALLTAB), 2)
            adj = ((mask & (mask >> 1)).bit_count()
                   + (mask & (mask >> W)).bit_count()
                   + (mask & (mask >> (W - 1))).bit_count()
                   + (mask & (mask >> (W + 1))).bit_count())
            if adj * 2 > walls and walls < 6 * manh:
                g = list(bytearray(b'#' * W + block + b'\n' + b'#' * W))
                return plain_grid(g, W, s + W, e + W)
        elif est * 5 > len(block) * 2:
            # Corridor-like mazes (perfect / lightly looped) have almost no
            # 2x2 open blocks; plain BFS beats Dial there.
            mask = int(block.translate(OPENTAB), 2)
            sq = (mask & (mask >> 1) & (mask >> W) & (mask >> (W + 1))).bit_count()
            if sq * 16 < len(block) - est:
                g = list(bytearray(b'#' * W + block + b'\n' + b'#' * W))
                return plain_grid(g, W, s + W, e + W)
    # Dial-bucket A*: f = g + Manhattan only ever takes the current bucket
    # value F or F + 2, so two LIFO stacks replace the bucket array. The
    # LIFO order dives along equal-f plateaus straight to the exit.
    g = list(bytearray(b'#' * W + block + b'\n' + b'#' * W))
    sp = s + W
    ep = e + W
    F = manh
    limit = manh + manh // 5 + 50
    cur = [sp]
    nxt = []
    while cur or nxt:
        if F > limit:
            # The path detours far beyond Manhattan (perfect maze, long
            # serpentine): finish with BFS levels from this frontier.
            return bfs_continue(g, W, ep, cur, nxt, F, er, ec)
        ca = cur.append
        na = nxt.append
        while cur:
            p = cur.pop()
            if g[p] == 35:
                continue
            g[p] = 35
            if p == ep:
                return F
            q, c = divmod(p, W)
            if g[p + 1] > 35:
                (ca if c < ec else na)(p + 1)
            if g[p - 1] > 35:
                (ca if c > ec else na)(p - 1)
            if g[p + W] > 35:
                (ca if q <= er else na)(p + W)
            if g[p - W] > 35:
                (ca if q > er + 1 else na)(p - W)
        cur, nxt = nxt, []
        F += 2
    return -1


def main():
    in_dir = os.environ.get('MAKEFUN_INPUT_DIR') or '/input'
    out_dir = (os.environ.get('MAKEFUN_OUTPUT_DIR')
               or os.environ.get('OUT_DIR') or '/output')
    name = None
    for fn in sorted(os.listdir(in_dir)):
        if fn.endswith('.in'):
            name = fn
            break
    with open(os.path.join(in_dir, name), 'rb') as fh:
        data = fh.read()
    answers = [str(solve(block)) for block in data.strip(b'\n').split(b'\n\n')]
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + '.out'), 'w') as fh:
        fh.write('\n'.join(answers) + '\n')


if __name__ == '__main__':
    main()
