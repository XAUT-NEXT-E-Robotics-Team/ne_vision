import asyncio
import contextlib
import os
import secrets
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

from fastapi import FastAPI, Request, WebSocket
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse, Response
from fastapi.staticfiles import StaticFiles

from .config_manager import Config
from .daemon_config import WEB, load, token
from .ipc_server import IPC, Client
from .log_buffer import Logs
from .process_manager import Manager
from .recorder import Recorder
from .replay import Replay
from .sys_metrics import metrics


class Hub:
    def __init__(self, cfg, paths):
        self.cfg = cfg
        self.paths = paths
        self.logs = Logs(cfg["log_file"])
        self.manager = Manager(cfg, paths, self.logs)
        self.rec = Recorder(cfg["recording"], paths)
        self.ipc = IPC(Path(cfg["socket_path"]).expanduser(), self)
        self.clients = set()
        self.latest = {}
        self.frames = deque()
        self.stats = {}
        self.online = False
        self.name = (
            self.manager.selected["label"]
            if self.manager.selected
            else cfg["adapter"]["name"]
        )
        self.auto = cfg["recording"]["auto_record_on_start"]

    async def connect(self, p):
        self.online = True
        self.manager.external = not self.manager.running
        self.name = p.payload()["adapter"]
        self.logs(f"Connected to {self.name}")
        await self.packet(p)
        if self.auto and not self.rec.active:
            await asyncio.to_thread(self.rec.start, self.name)

    def disconnect(self):
        self.online = False
        self.manager.external = False
        self.latest.clear()
        self.frames.clear()
        if not self.rec.active:
            self.rec.anchor = None
        self.logs("Vision disconnected", "WARN")

    async def packet(self, p):
        if p.kind == 2:
            self.frames.append(time.monotonic())
        elif p.kind == 10:
            j = p.payload()
            self.logs(j["text"], j.get("level"))
        else:
            self.latest[p.kind] = (p, p.payload(), time.monotonic())
        if self.rec.active or p.kind == 1:
            try:
                await asyncio.to_thread(self.rec.write, p)
            except OSError as e:
                self.logs(str(e), "ERROR")
                with contextlib.suppress(OSError):
                    await asyncio.to_thread(self.rec.stop)
        for c in self.clients:
            c.offer(p)

    def health(self):
        now = time.monotonic()
        while self.frames and self.frames[0] < now - 1:
            self.frames.popleft()
        aim = self.latest.get(5)
        a = aim[1] if aim and now - aim[2] < 1 and aim[1].get("has_target") else {}
        robot = self.latest.get(8, self.latest.get(3, (None, {})))[1]
        return dict(
            running=self.manager.running or self.online,
            fps=len(self.frames),
            recording=bool(self.rec.active),
            target_locked=bool(a),
            our_color=robot.get("our_color"),
            target_dis=a.get("model_dis"),
            target_omega=a.get("model_omega"),
            cpu=self.stats.get("cpu"),
            mem=self.stats.get("mem"),
            port=self.cfg["port"],
        )

    async def monitor(self):
        tick = 0
        while True:
            try:
                self.stats = await asyncio.to_thread(metrics, self.rec.root)
                await asyncio.to_thread(self.manager.refresh_serial)
                if tick % 5 == 0 and not self.manager.running:
                    await asyncio.to_thread(self.manager.refresh_artifacts)
                tick += 1
            except Exception as e:
                self.logs(str(e), "WARN")
            await asyncio.sleep(1)

    async def status(self, ws):
        # 首次连接仅下发最近 200 条日志，避免 3000 行日志打爆单帧 WS（完整日志可点下载）。
        seq = max(0, self.logs.serial - 200)
        while True:
            lines = [l for l in self.logs.lines if l["id"] > seq][-200:]
            seq = self.logs.serial
            perms = self.manager.permissions()
            adapter_label = (
                self.name
                if self.online
                else (
                    self.manager.selected["label"]
                    if self.manager.selected
                    else "无编译产物"
                )
            )
            await ws.send_json(
                dict(
                    **self.health(),
                    **perms,
                    online=self.online,
                    external=self.manager.external,
                    adapter=adapter_label,
                    artifacts=self.manager.public_artifacts(),
                    selected_artifact=self.manager.selected_id,
                    nav_serial_running=self.manager.nav_serial_running,
                    config_files=list(self.paths.keys()),
                    metrics=self.stats,
                    record=self.rec.active,
                    logs=lines,
                )
            )
            await asyncio.sleep(0.4)


def create_app(path, secret):
    cfg, paths = load(path)
    hub = Hub(cfg, paths)
    rec = hub.rec
    config = Config(paths)

    @contextlib.asynccontextmanager
    async def lifespan(app):
        await hub.ipc.start()
        monitor = asyncio.create_task(hub.monitor())
        try:
            if cfg["auto_start_vision"]:
                try:
                    await hub.manager.control("start")
                except OSError as e:
                    hub.logs(str(e), "ERROR")
            yield
        finally:
            monitor.cancel()
            if not hub.manager.external:
                await hub.manager.control("stop")
            await hub.ipc.close()
            await asyncio.to_thread(rec.stop)

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)

    def authorized(s):
        return not secret or secrets.compare_digest(s.encode(), secret.encode())

    @app.middleware("http")
    async def auth(request: Request, call_next):
        if (
            secret
            and request.url.path.startswith("/api/")
            and request.url.path != "/api/health"
            and not authorized(request.headers.get("x-nv-token", ""))
        ):
            return JSONResponse({"detail": "访问令牌无效"}, 401)
        return await call_next(request)

    @app.exception_handler(OSError)
    @app.exception_handler(ValueError)
    async def bad(request, e):
        return JSONResponse({"detail": str(e)}, 400)

    @app.get("/api/health")
    async def health():
        return hub.health()

    @app.websocket("/ws")
    async def live(ws: WebSocket):
        await ws.accept()
        if secret:
            try:
                if not authorized(await asyncio.wait_for(ws.receive_text(), 5)):
                    await ws.close(1008)
                    return
            except Exception:
                return
        c = Client()
        hub.clients.add(c)
        for k in sorted(hub.latest):
            c.offer(hub.latest[k][0])
        jobs = [asyncio.create_task(fn(ws)) for fn in (c.send, hub.status)]
        try:
            await asyncio.wait(jobs, return_when=asyncio.FIRST_COMPLETED)
        finally:
            hub.clients.discard(c)
            for job in jobs:
                job.cancel()
            await asyncio.gather(*jobs, return_exceptions=True)

    @app.get("/api/artifacts")
    async def artifacts():
        await asyncio.to_thread(hub.manager.refresh_artifacts)
        await asyncio.to_thread(hub.manager.refresh_serial)
        return dict(
            artifacts=hub.manager.public_artifacts(),
            selected=hub.manager.selected_id,
            nav_serial_running=hub.manager.nav_serial_running,
            **hub.manager.permissions(),
        )

    @app.post("/api/adapter")
    async def select_adapter(body: dict):
        selected = hub.manager.select(str(body.get("id", "")))
        if not hub.online:
            hub.name = selected["label"]
        return dict(
            selected=hub.manager.selected_id,
            artifacts=hub.manager.public_artifacts(),
            **hub.manager.permissions(),
        )

    @app.post("/api/process/{action}")
    async def process(action: str):
        try:
            await hub.manager.control(action)
        except OSError as e:
            hub.logs(str(e), "ERROR")
            raise
        return hub.health()

    @app.get("/api/logs")
    async def logs():
        if hub.logs.path and hub.logs.path.is_file():
            return FileResponse(hub.logs.path)
        return PlainTextResponse(hub.logs.export())

    @app.get("/api/config/{name}")
    def get(name: str):
        return config.edit(name)

    @app.put("/api/config/{name}")
    def put(name: str, body: dict):
        return config.edit(name, body)

    @app.get("/api/boot")
    def boot():
        supported = sys.platform == "linux" and Path("/run/systemd/system").exists()
        return dict(
            supported=supported,
            enabled=supported
            and subprocess.run(
                [
                    "systemctl",
                    "--user",
                    "is-enabled",
                    "--quiet",
                    "ne-vision-web.service",
                ]
            ).returncode
            == 0,
        )

    @app.post("/api/boot/{enabled}")
    def set_boot(enabled: bool):
        if not boot()["supported"]:
            raise ValueError("仅支持 Linux systemd")
        result = subprocess.run(
            [
                WEB / "systemd/install_web_autostart.sh",
                "enable" if enabled else "disable",
            ],
            capture_output=True,
            text=True,
        )
        if result.returncode:
            raise ValueError(result.stderr)
        return boot()

    @app.post("/api/record/{action}")
    async def record(action: str):
        if action == "start":
            await asyncio.to_thread(rec.start, hub.name)
        elif action == "stop":
            await asyncio.to_thread(rec.stop)
        else:
            raise ValueError(action)
        return hub.health()

    @app.get("/api/recordings")
    def recordings():
        return rec.list()

    @app.post("/api/recordings/{key}/lock")
    def lock(key: str, locked: bool):
        rec.change(key, locked)
        return True

    @app.delete("/api/recordings/{key}")
    def delete(key: str):
        rec.change(key)
        return True

    @app.get("/api/recordings/{key}/download")
    def download(key: str):
        return FileResponse(rec.path(key) / "data.nvrec", filename=key + ".nvrec")

    @app.get("/api/recordings/{key}/snapshot")
    def snapshot(key: str):
        return {p.name: p.read_text() for p in rec.path(key).glob("*.yaml")}

    @app.get("/api/recordings/{key}/summary")
    def summary(key: str):
        return Replay(rec.path(key)).summary()

    @app.get("/api/recordings/{key}/seek")
    def seek(key: str, mono_ns: int, tolerance_ms: int = 80):
        return Response(
            b"".join(Replay(rec.path(key)).seek(mono_ns, tolerance_ms * 1000000)),
            media_type="application/octet-stream",
        )

    @app.get("/api/recordings/{key}/curves")
    def curves(key: str, start: int, end: int):
        return Response(
            b"".join(Replay(rec.path(key)).curves(start, end)),
            media_type="application/octet-stream",
        )

    dist = WEB / "frontend/dist"
    if dist.exists():
        app.mount("/", StaticFiles(directory=dist, html=True))
    return app


if __name__ == "__main__":
    import uvicorn

    path = Path(os.getenv("NV_DAEMON_CONFIG", WEB / "daemon/daemon.yaml")).resolve()
    cfg, _ = load(path)
    secret = os.getenv("NV_WEB_TOKEN") or (token() if cfg.get("auth_enabled", False) else "")
    if secret and not os.getenv("NV_WEB_TOKEN"):
        print("Console token file: ~/.config/ne-vision/token", flush=True)
    uvicorn.run(
        create_app(path, secret),
        host=cfg["host"],
        port=cfg["port"],
        ws_per_message_deflate=False,
    )
