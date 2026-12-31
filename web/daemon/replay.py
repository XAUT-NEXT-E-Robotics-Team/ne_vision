from bisect import bisect_left, bisect_right
from collections import defaultdict
from functools import lru_cache

from .protocol import INDEX


def prior(rows, t):
    i = bisect_right(rows, t, key=lambda r: r[0])
    return rows[i - 1] if i else None


def nearest(rows, t):
    if not rows:
        return None
    i = bisect_left(rows, t, key=lambda r: r[0])
    return min(rows[max(0, i - 1) : i + 1], key=lambda r: abs(r[0] - t))


@lru_cache(maxsize=2)
def channels(path, version):
    result = defaultdict(list)
    for t, k, pos, n in INDEX.iter_unpack(path.read_bytes()):
        result[k].append((t, pos, n))
    for rows in result.values():
        rows.sort()
    return dict(result)


class Replay:
    def __init__(self, path):
        idx = path / "index.bin"
        self.rows = channels(idx, idx.stat().st_mtime_ns)
        self.data = path / "data.nvrec"

    def summary(self):
        frames = self.rows.get(2, [])
        return dict(
            frames=[str(x[0]) for x in frames],
            markers=[str(x[0]) for x in self.rows.get(1, [])],
            counts={k: len(v) for k, v in self.rows.items()},
        )

    def seek(self, t, tolerance=80_000_000):
        image = nearest(self.rows.get(2), t)
        if image:
            t = image[0]
        rows = []
        for k, items in self.rows.items():
            if k == 10:
                continue
            row = image if k == 2 else prior(items, t)
            if k == 1 and not row:
                row = items[0]
            if row and (k in (1, 2, 8, 9) or t - row[0] <= tolerance):
                rows.append((k, row))
        with self.data.open("rb") as f:
            for _, (_, pos, n) in sorted(rows):
                f.seek(pos)
                yield f.read(n)

    def curves(self, start, end):
        with self.data.open("rb") as f:
            for k in (5, 6, 7):
                items = self.rows.get(k, [])
                a = bisect_left(items, start, key=lambda r: r[0])
                b = bisect_right(items, end, key=lambda r: r[0])
                for _, pos, n in items[a : b : max(1, (b - a + 2999) // 3000)]:
                    f.seek(pos)
                    yield f.read(n)
