import asyncio
import os
import signal

from .artifacts import detect_nav_serial, discover_artifacts
from .daemon_config import ROOT


class Manager:
    def __init__(self, cfg, paths, log):
        self.cfg = cfg
        self.paths = paths
        self.log = log
        self.proc = None
        self.external = False
        self.want = False
        self.guard = asyncio.Lock()
        self.restart = None
        self.watcher = None
        self.nav_serial_running = False
        self.artifacts = []
        self.selected_id = None
        self.refresh_artifacts()

    def refresh_artifacts(self):
        self.artifacts = discover_artifacts(ROOT, self.cfg, self.paths)
        ids = [a["id"] for a in self.artifacts]
        if self.selected_id not in ids:
            self.selected_id = ids[0] if ids else None
        return self.artifacts

    def refresh_serial(self):
        self.nav_serial_running = detect_nav_serial()
        return self.nav_serial_running

    @property
    def selected(self):
        for a in self.artifacts:
            if a["id"] == self.selected_id:
                return a
        return None

    def select(self, artifact_id: str):
        if self.running:
            raise ValueError("运行中无法切换编译产物，请先停止")
        self.refresh_artifacts()
        for a in self.artifacts:
            if a["id"] == artifact_id:
                self.selected_id = artifact_id
                return a
        raise ValueError(f"未找到编译产物: {artifact_id}")

    @property
    def running(self):
        return self.proc is not None and self.proc.returncode is None

    def permissions(self):
        target = self.selected
        serial_on = self.nav_serial_running
        if self.external and not self.running:
            return dict(
                can_start=False,
                can_stop=False,
                can_restart=False,
                control_reason="外部自瞄进程运行中，仅可可视化查看",
            )
        if target is None:
            return dict(
                can_start=False,
                can_stop=self.running,
                can_restart=False,
                control_reason="未检测到可用编译产物",
            )
        if serial_on and target.get("uses_serial"):
            return dict(
                can_start=False,
                can_stop=self.running,
                can_restart=False,
                control_reason="导航串口运行中，禁止启动或重启含串口的实机程序",
            )
        return dict(
            can_start=not self.running,
            can_stop=self.running,
            can_restart=True,
            control_reason="",
        )

    def public_artifacts(self):
        return [
            dict(
                id=a["id"],
                label=a["label"],
                kind=a["kind"],
                uses_serial=a["uses_serial"],
            )
            for a in self.artifacts
        ]

    async def capture(self, reader):
        while True:
            try:
                chunk = await reader.readline()
            except ValueError:
                self.log("Oversized log line dropped", "WARN")
                continue
            if not chunk:
                break
            self.log(chunk.decode(errors="replace").rstrip())

    async def watch(self, proc):
        await asyncio.gather(
            self.capture(proc.stdout),
            self.capture(proc.stderr),
            proc.wait(),
            return_exceptions=True,
        )
        if self.proc != proc:
            return
        self.log(
            f"Vision exited ({proc.returncode})",
            "ERROR" if self.want and proc.returncode else "INFO",
        )
        self.proc = None
        if (
            self.want
            and proc.returncode
            and self.cfg["auto_restart"]
            and not (self.selected and self.selected.get("uses_serial") and self.refresh_serial())
        ):
            self.restart = asyncio.create_task(self.retry())

    async def retry(self):
        await asyncio.sleep(3)
        async with self.guard:
            if (
                self.want
                and not self.external
                and not self.running
                and not (self.selected and self.selected.get("uses_serial") and self.refresh_serial())
            ):
                await self.launch()

    async def launch(self):
        target = self.selected
        if target is None:
            raise ValueError("未检测到可用编译产物")
        env = dict(os.environ, **target.get("env", {}))
        self.proc = await asyncio.create_subprocess_exec(
            *target["command"],
            cwd=ROOT,
            env=env,
            start_new_session=True,
            stdout=-1,
            stderr=-1,
            limit=1048576,
        )
        self.want = True
        self.log(f"Vision started [{target['label']}] (PID {self.proc.pid})")
        self.watcher = asyncio.create_task(self.watch(self.proc))

    async def control(self, action):
        async with self.guard:
            if action not in ("start", "stop", "restart"):
                raise ValueError(action)
            self.refresh_artifacts()
            self.refresh_serial()
            if self.external and not self.running:
                raise ValueError("外部进程仅可观察")
            target = self.selected
            if (
                action in ("start", "restart")
                and target is not None
                and target.get("uses_serial")
                and self.nav_serial_running
            ):
                raise ValueError("导航串口运行中，禁止启动或重启含串口的实机程序")
            if action != "start":
                self.want = False
                if self.restart:
                    self.restart.cancel()
                if self.running:
                    proc = self.proc
                    try:
                        os.killpg(proc.pid, signal.SIGTERM)
                        try:
                            await asyncio.wait_for(proc.wait(), 5)
                        except asyncio.TimeoutError:
                            os.killpg(proc.pid, signal.SIGKILL)
                            await proc.wait()
                    except ProcessLookupError:
                        pass
                    await self.watcher
            if action != "stop" and not self.running:
                await self.launch()
