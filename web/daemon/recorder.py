import json
import os
import re
import shutil
import time
from datetime import datetime
from pathlib import Path
from threading import RLock

from .protocol import HEADER, INDEX, header


def save(path, m):
    tmp = path / "meta.tmp"
    tmp.write_text(json.dumps(m, ensure_ascii=False, indent=2))
    os.replace(tmp, path / "meta.json")


def account(m, k, t, size):
    m["size"] = size
    if k == 2:
        m["frames"] += 1
    if k in (1, 9, 10):
        return
    m["start_ns"] = str(min(t, int(m["start_ns"] or t)))
    m["end_ns"] = str(max(t, int(m["end_ns"] or t)))
    m["duration"] = (int(m["end_ns"]) - int(m["start_ns"])) / 1e9


class Recorder:
    def __init__(self, cfg, paths):
        self.cfg = cfg
        self.paths = paths
        self.root = Path(cfg["save_dir"]).expanduser() / "recordings"
        self.root.mkdir(parents=True, exist_ok=True)
        self.active = None
        self.anchor = None
        self.next_prune = 0
        self.lock = RLock()
        for m in self.list():
            if not m["finalized"]:
                self.recover(m)

    def path(self, key):
        if not re.fullmatch(r"\d{8}_\d{6}_[\w.-]+", key):
            raise ValueError("Invalid recording")
        path = self.root / key
        if path.is_symlink() or not (path / "data.nvrec").is_file():
            raise ValueError("Missing recording")
        return path

    def list(self):
        out = []
        for p in self.root.glob("*/meta.json"):
            try:
                m = json.loads(p.read_text())
                if m.get("format") == "NVDB1" and self.path(m["id"]) == p.parent:
                    out.append(m)
            except (OSError, ValueError, KeyError):
                continue
        return sorted(out, key=lambda x: x["created"], reverse=True)

    def change(self, key, locked=None):
        with self.lock:
            p = self.path(key)
            m = json.loads((p / "meta.json").read_text())
            if not m["finalized"]:
                raise ValueError("Recording in progress")
            if locked is None:
                if m["locked"]:
                    raise ValueError("Recording locked")
                shutil.rmtree(p)
            else:
                m["locked"] = locked
                save(p, m)

    def prune(self):
        items = self.list()
        total = sum(m["size"] for m in items)
        if self.active:
            total += self.active["size"]
        for m in reversed(items):
            if (
                self.cfg["policy"] == "limit_total_size"
                and total <= self.cfg["max_total_gb"] * 1e9
            ):
                break
            if m["locked"] or not m["finalized"] or m is items[0]:
                continue
            self.change(m["id"])
            total -= m["size"]
        # 记录增长至预算边界才重新扫描目录，避免每帧进行文件系统查询。
        if self.active:
            self.next_prune = self.active["size"] + max(
                1_000_000, self.cfg["max_total_gb"] * 1e9 - total
            )

    def start(self, name):
        with self.lock:
            if self.active:
                return
            name = re.sub(r"[^\w.-]", "_", name)[:80] or "vision"
            key = datetime.now().strftime("%Y%m%d_%H%M%S_") + name
            path = self.root / key
            if path.exists():
                path = self.root / (key + "_" + str(time.time_ns()))
            path.mkdir()
            for label, src in self.paths.items():
                if label != "daemon" and src.is_file():
                    shutil.copyfile(src, path / (label + ".yaml"))
            m = dict(
                format="NVDB1",
                id=path.name,
                adapter=name,
                created=time.time(),
                frames=0,
                size=0,
                start_ns=None,
                end_ns=None,
                duration=0,
                locked=False,
                finalized=False,
            )
            self.data = (path / "data.nvrec").open("wb")
            self.index = (path / "index.bin").open("wb")
            save(path, m)
            self.active = m
            if self.anchor:
                self.append(self.anchor)
            self.prune()

    def stop(self):
        with self.lock:
            m = self.active
            if not m:
                return
            self.active = None
            try:
                self.data.close()
            finally:
                self.index.close()
            m.update(finalized=True, ended=time.time())
            save(self.root / m["id"], m)
            self.prune()

    def write(self, p):
        with self.lock:
            if p.kind == 1:
                previous = self.anchor
                self.anchor = p
                if (
                    self.active
                    and previous
                    and previous.payload().get("session_id")
                    != p.payload().get("session_id")
                ):
                    self.stop()
                    self.start(p.payload()["adapter"])
                    return
            m = self.active
            if not m:
                return
            if (
                m["duration"] >= self.cfg["max_segment_min"] * 60
                or m["size"]
                >= min(self.cfg["max_segment_gb"], self.cfg["max_total_gb"]) * 1e9
            ):
                self.stop()
                self.start(m["adapter"])
                if p.kind == 1:
                    return
            self.append(p)
            if (
                self.cfg["policy"] == "limit_total_size"
                and self.active["size"] >= self.next_prune
            ):
                self.prune()

    def append(self, p):
        pos = self.data.tell()
        self.data.write(p.raw)
        self.index.write(INDEX.pack(p.stamp, p.kind, pos, len(p.raw)))
        account(self.active, p.kind, p.stamp, self.data.tell() + self.index.tell())

    def recover(self, m):
        path = self.path(m["id"])
        m.update(frames=0, size=0, start_ns=None, end_ns=None, duration=0)
        with (
            (path / "data.nvrec").open("r+b") as f,
            (path / "index.bin").open("wb") as idx,
        ):
            size = os.fstat(f.fileno()).st_size
            pos = 0
            while pos + HEADER.size <= size:
                try:
                    k, t, _, n = header(f.read(HEADER.size))
                except ValueError:
                    break
                n += HEADER.size
                if pos + n > size:
                    break
                idx.write(INDEX.pack(t, k, pos, n))
                pos += n
                f.seek(pos)
                account(m, k, t, pos + idx.tell())
            f.truncate(pos)
        m.update(finalized=True, recovered=True)
        save(path, m)
