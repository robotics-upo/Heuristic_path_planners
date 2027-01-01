"""Own reader of OctoMap .bt files and own path checks; no code of the authors is used here."""
import numpy as np
from scipy.spatial import cKDTree


def read_bt(path):
    with open(path, 'rb') as f:
        data = f.read()
    start = data.index(b'data\n') + 5
    res = float([ln for ln in data[:start].decode().split('\n') if ln.startswith('res')][0].split()[1])
    stream = iter(data[start:])
    occ, free = [], []

    def rec(key, depth):
        first, second = next(stream), next(stream)
        size = 1 << (15 - depth)
        kinds = [((first if c < 4 else second) >> ((c % 4) * 2)) & 3 for c in range(8)]
        for c, kind in enumerate(kinds):
            k = (key[0] + (size if c & 1 else 0), key[1] + (size if c & 2 else 0), key[2] + (size if c & 4 else 0))
            if kind == 2:
                occ.append(k + (size,))
            elif kind == 1:
                free.append(k + (size,))
            elif kind == 3:
                rec(k, depth + 1)
    rec((0, 0, 0), 0)
    occ, free = np.array(occ), np.array(free).reshape(-1, 4)
    both = np.vstack([occ, free])
    low = both[:, :3].min(0)
    occ[:, :3] -= low
    return res, occ


class RawMap:
    """Occupied leaves of the map, in metres from the lower corner, without inflation."""

    def __init__(self, path):
        self.res, occ = read_bt(path)
        cells = []
        for x, y, z, s in occ:
            g = np.mgrid[0:s, 0:s, 0:s].reshape(3, -1).T
            cells.append(g + (x, y, z))
        self.cells = np.vstack(cells)
        self.shape = self.cells.max(0) + 2
        self.grid = np.zeros(self.shape, bool)
        self.grid[tuple(self.cells.T)] = True
        self.tree = cKDTree((self.cells + 0.5) * self.res)

    def hits(self, pts, eps=1e-4):
        """Points strictly inside an occupied cell."""
        q = pts / self.res
        i = np.floor(q).astype(int)
        frac = q - i
        inside = np.all((frac > eps) & (frac < 1 - eps), 1) & np.all((i >= 0) & (i < self.shape), 1)
        out = np.zeros(len(pts), bool)
        out[inside] = self.grid[tuple(i[inside].T)]
        return out

    def dist(self, pts):
        return self.tree.query(pts)[0]


def sample(path, step):
    p = np.asarray(path, float)
    out = [p[:1]]
    for a, b in zip(p[:-1], p[1:]):
        n = int(np.ceil(np.linalg.norm(b - a) / step))
        if n:
            out.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
    return np.vstack(out)


def heading(path, authors):
    """Mean and sum of the heading changes above 2 degrees. authors=True copies their (x, y, y) vectors."""
    p = np.asarray(path, float)
    p = p[np.r_[True, np.any(np.diff(p, axis=0) != 0, 1)]]
    if authors:
        p = p[:, [0, 1, 1]]
    a, b = p[:-2] - p[1:-1], p[2:] - p[1:-1]
    na, nb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
    cos = (a * b).sum(1) / np.where(na * nb > 0, na * nb, 1)
    ang = np.pi - np.arccos(np.clip(cos, -1, 1))
    ang = np.degrees(ang[ang > np.radians(2)])
    return (float(ang.mean()) if len(ang) else 0.0), float(ang.sum())


def evaluate(row, pair, raw, cell=0.2):
    """Validity and metrics of one path (waypoints in planner cells, goal first)."""
    path = np.array(row['path'][::-1], float).reshape(-1, 3)
    out = {'valid': False}
    if not row['solved'] or len(path) < 2:
        return out
    ends = np.array_equal(path[0], pair[:3]) and np.array_equal(path[-1], pair[3:])
    metres = path * cell
    pts = sample(metres, 0.02)
    hit = int(raw.hits(pts).sum())
    d = raw.dist(sample(metres, 0.1))
    mean_a, _ = heading(path, True)
    mean_t, sum_t = heading(path, False)
    length = float(np.linalg.norm(np.diff(metres, axis=0), axis=1).sum())
    out.update(valid=bool(ends and hit == 0), ends=bool(ends), hits=hit, clear_mean=float(d.mean()), clear_min=float(d.min()),
               head_authors=mean_a, head_true=mean_t, head_sum=sum_t, length=length,
               max_seg=float(np.linalg.norm(np.diff(path, axis=0), axis=1).max()),
               ms=float(np.mean(row['ms'])), explored=row['explored'])
    return out
