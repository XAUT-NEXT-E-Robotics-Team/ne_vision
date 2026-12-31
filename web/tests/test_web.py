import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from fastapi.testclient import TestClient

from daemon.config_manager import Config
from daemon.daemon_config import WEB, load
from daemon.protocol import decode, encode
from daemon.recorder import Recorder, save
from daemon.replay import Replay, prior
from daemon.server import create_app


class Web(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.file = self.root / "daemon.yaml"
        self.sock = str(self.root / "uds")
        self.file.write_text(
            (WEB / "daemon/daemon.yaml")
            .read_text()
            .replace("~/ne_vision_data", str(self.root))
            .replace("/tmp/ne_vision_debug.sock", self.sock)
            .replace("install/bin/ne_vision_reality", sys.executable)
            .replace("args: []", 'args: ["-c", "import sys; print(123); sys.exit(3)"]')
        )
        self.cfg, self.paths = load(self.file)
        self.r = Recorder(self.cfg["recording"], self.paths)

    def test_protocol(self):
        p = encode(3, 2**58 + 1, dict(a=None), 55)
        self.assertEqual(decode(p.raw), p)
        self.assertIsNone(p.payload()["a"])
        for raw in [p.raw[:-1], b"XXXX" + p.raw[4:]]:
            with self.assertRaises(ValueError):
                decode(raw)

    def test_index(self):
        r = self.r
        r.start("test")
        for p in [
            encode(1, 150, {}),
            encode(7, 130, {}),
            encode(2, 100, b"jpeg"),
            encode(7, 95, {}),
            encode(2, 200, b"jpg"),
        ]:
            r.write(p)
        d = r.path(r.active["id"])
        r.data.close()
        r.index.close()
        with (d / "data.nvrec").open("ab") as f:
            f.write(b"NVDB")
        (d / "index.bin").write_bytes(b"")
        r = Recorder(self.cfg["recording"], self.paths)
        self.assertTrue(r.list()[0]["recovered"])
        rp = Replay(d)
        self.assertEqual(rp.summary()["frames"], ["100", "200"])
        self.assertEqual([decode(x).stamp for x in rp.seek(109)], [150, 100, 95])
        self.assertEqual(len(list(rp.seek(109, 3))), 2)
        self.assertIsNone(prior([(100,)], 99))
        self.assertEqual([decode(x).stamp for x in rp.curves(90, 150)], [95, 130])

    # === [AI实现] 开始 ===
    def test_impact_seek(self):
        # 超过 JS 安全整数上限。控制包晚 20 ms，落点包晚到且乱序。
        t = 2**58 + 1
        r = self.r
        r.start("test")
        path = r.path(r.active["id"])
        for p in [
            encode(2, t, b"jpeg"),
            encode(6, t + 20_000_000, dict(cap_stamp=str(t))),
            encode(5, t + 1, dict(impact_point=[4, 0, 0])),
            encode(5, t, dict(impact_point=[3, 0, 0])),
            encode(5, t - 1, dict(impact_point=[2, 0, 0])),
        ]:
            r.write(p)
        r.stop()
        replay = Replay(path)
        rows = {decode(x).kind: decode(x) for x in replay.seek(t + 1, 0)}
        self.assertEqual(rows[2].stamp, rows[5].stamp)
        self.assertEqual(rows[5].payload()["impact_point"], [3, 0, 0])
        self.assertNotIn(6, rows)
        self.assertIn(6, [decode(x).kind for x in replay.curves(t, t + 20_000_000)])
    # === [AI实现] 结束 ===

    def test_retention(self):
        r = self.r
        self.assertEqual(r.cfg["max_total_gb"], 20)
        for i in range(4):
            r.start("demo")
            r.stop()
        items = r.list()
        for m in items:
            m["size"] = 6_000_000_000
            save(r.path(m["id"]), m)
        old = items[-1]["id"]
        r.change(old, True)
        r.prune()
        self.assertEqual(
            [m["id"] for m in r.list()], [items[0]["id"], items[1]["id"], old]
        )
        r.cfg["policy"] = "latest_only"
        r.prune()
        self.assertEqual(len(r.list()), 2)
        r.change(old, False)
        r.prune()
        self.assertEqual(len(r.list()), 1)

    def test_rotation(self):
        r = self.r
        r.cfg["max_segment_min"] = 0.01
        r.start("demo")
        for t in [1, 10**9, 2 * 10**9]:
            r.write(encode(2, t, b"x"))
        r.stop()
        self.assertEqual(len(r.list()), 2)

    def test_yaml(self):
        p = self.root / "config.yaml"
        p.write_text(
            'path: "<SHARE_DIR>/abc" # 保留\nexe: <EXE_DIR>\njpeg_quality: 75\n'
        )
        c = Config(dict(config=p))
        d = c.edit("config")
        d.pop("raw")
        d["data"]["jpeg_quality"] = 90
        c.edit("config", d)
        self.assertIn('"<SHARE_DIR>/abc" # 保留', p.read_text())
        self.assertIn("<EXE_DIR>", p.read_text())
        self.assertIn("75", p.with_suffix(".yaml.bak").read_text())
        for raw in ["bad: [", "path: x\nexe: 1\njpeg_quality: 101"]:
            with self.assertRaises(ValueError):
                c.edit("config", dict(raw=raw, revision=c.edit("config")["revision"]))

    def test_smoke(self):
        with TestClient(create_app(self.file, "test")) as c:
            self.assertEqual(c.get("/api/recordings").status_code, 401)
            c.headers.update({"x-nv-token": "test"})
            for name in self.paths:
                self.assertEqual(c.get("/api/config/" + name).status_code, 200)
            c.post("/api/process/start").raise_for_status()
            time.sleep(0.3)
            self.assertFalse(c.get("/api/health").json()["running"])
            self.assertIn("123", c.get("/api/logs").text)
            c.post("/api/record/start").raise_for_status()
            with c.websocket_connect("/ws") as ws:
                ws.send_text("test")
                proc = subprocess.Popen(
                    [sys.executable, "-m", "daemon.mock_producer", self.sock], cwd=WEB
                )
                try:
                    for _ in range(40):
                        msg = ws.receive()
                        if msg.get("bytes") and decode(msg["bytes"]).kind == 2:
                            break
                    else:
                        self.fail("No image")
                    self.assertTrue(c.get("/api/health").json()["target_locked"])
                finally:
                    proc.terminate()
                    proc.wait(5)
            c.post("/api/record/stop").raise_for_status()
            key = c.get("/api/recordings").json()[0]["id"]
            url = "/api/recordings/" + key
            stamp = c.get(url + "/summary").json()["frames"][0]
            self.assertTrue(
                c.get(url + "/seek?mono_ns=" + stamp).content.startswith(b"NVDB")
            )
            self.assertIn("config.yaml", c.get(url + "/snapshot").json())

    def test_reconnect(self):
        r = self.r
        r.write(encode(1, 50, dict(session_id="first", adapter="one")))
        r.start("one")
        r.write(encode(2, 55, b"x"))
        r.write(encode(1, 80, dict(session_id="second", adapter="two")))
        r.write(encode(2, 85, b"y"))
        r.stop()
        self.assertEqual([x["frames"] for x in r.list()], [1, 1])
        self.assertEqual(r.list()[0]["adapter"], "two")

    def test_slow_client(self):
        from daemon.ipc_server import Client

        client = Client()
        for i in range(500):
            client.offer(encode(2, i, b"jpeg"))
        self.assertEqual(client.queue.qsize(), 1)
        self.assertEqual(client.image.stamp, 499)
        for i in range(500):
            client.offer(encode(7, i, {}))
        self.assertTrue(client.queue.full())
        client.offer(encode(2, 501, b"jpeg"))
        self.assertEqual(client.image.stamp, 501)

    def test_config_conflict(self):
        cfg = Config(self.paths)
        d = cfg.edit("daemon")
        cfg.edit(
            "daemon", dict(revision=d["revision"], raw=d["raw"].replace("9527", "9528"))
        )
        with self.assertRaises(ValueError):
            cfg.edit("daemon", d)
        self.assertEqual(cfg.edit("daemon")["data"]["port"], 9528)

    def test_managed_shutdown(self):
        self.file.write_text(
            self.file.read_text().replace(
                "import sys; print(123); sys.exit(3)", "import time; time.sleep(30)"
            )
        )
        with TestClient(create_app(self.file, "test")) as c:
            c.headers.update({"x-nv-token": "test"})
            for action in ("start", "restart", "stop"):
                result = c.post("/api/process/" + action)
                result.raise_for_status()
                self.assertEqual(result.json()["running"], action != "stop")

    def test_automatic_restart(self):
        self.file.write_text(
            self.file.read_text().replace("auto_restart: false", "auto_restart: true")
        )
        with TestClient(create_app(self.file, "test")) as c:
            c.headers.update({"x-nv-token": "test"})
            c.post("/api/process/start").raise_for_status()
            for _ in range(60):
                if c.get("/api/logs").text.count("Vision started") >= 2:
                    break
                time.sleep(0.1)
            else:
                self.fail("Auto restart timed out")
            c.post("/api/process/stop").raise_for_status()

    def test_kill_timeout(self):
        self.file.write_text(
            self.file.read_text().replace(
                "import sys; print(123); sys.exit(3)",
                "import signal,time; signal.signal(signal.SIGTERM, signal.SIG_IGN); print(123,flush=True); time.sleep(30)",
            )
        )
        with TestClient(create_app(self.file, "test")) as c:
            c.headers.update({"x-nv-token": "test"})
            c.post("/api/process/start").raise_for_status()
            for _ in range(30):
                if "123" in c.get("/api/logs").text:
                    break
                time.sleep(0.05)
            c.post("/api/process/stop").raise_for_status()
            self.assertIn("exited (-9)", c.get("/api/logs").text)

    def test_artifacts_and_serial_lockout(self):
        from unittest.mock import patch

        from daemon import artifacts as art_mod
        from daemon import process_manager as pm_mod

        fake = [
            dict(
                id="ros2",
                label="ne_vision_ros2",
                kind="ros2",
                uses_serial=False,
                command=[sys.executable, "-c", "import time; time.sleep(30)"],
                env={},
                config_path="",
            ),
            dict(
                id="reality",
                label="ne_vision_reality",
                kind="reality",
                uses_serial=True,
                command=[sys.executable, "-c", "import time; time.sleep(30)"],
                env={},
                config_path="",
            ),
        ]
        with (
            patch.object(pm_mod, "discover_artifacts", return_value=fake),
            patch.object(pm_mod, "detect_nav_serial", return_value=True),
        ):
            with TestClient(create_app(self.file, "test")) as c:
                c.headers.update({"x-nv-token": "test"})
                info = c.get("/api/artifacts").json()
                self.assertEqual([a["id"] for a in info["artifacts"]], ["ros2", "reality"])
                self.assertTrue(info["nav_serial_running"])
                self.assertTrue(info["can_start"])
                self.assertTrue(info["can_restart"])
                # 导航串口运行时，无串口的 ROS 2 自瞄允许启动与重启
                c.post("/api/process/start").raise_for_status()
                self.assertTrue(c.get("/api/health").json()["running"])
                c.post("/api/process/restart").raise_for_status()
                self.assertTrue(c.get("/api/health").json()["running"])
                c.post("/api/process/stop").raise_for_status()
                # 切换到含串口的实机单体程序时，启动和重启都必须被阻止
                c.post("/api/adapter", json={"id": "reality"}).raise_for_status()
                info2 = c.get("/api/artifacts").json()
                self.assertFalse(info2["can_start"])
                self.assertFalse(info2["can_restart"])
                self.assertEqual(c.post("/api/process/start").status_code, 400)
                self.assertEqual(c.post("/api/process/restart").status_code, 400)
        # 验证无 ROS 2 环境下也能安全扫描不报错
        with patch.object(art_mod, "_ros_setup", return_value=None):
            found = art_mod.discover_artifacts(self.root, self.cfg, self.paths)
            self.assertTrue(all(a["kind"] != "ros2" for a in found))
