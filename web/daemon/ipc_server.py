import asyncio
import os
import socket

from .protocol import read


class Client:
    def __init__(self):
        self.queue = asyncio.Queue(96)
        self.image = None

    def offer(self, p):
        if p.kind == 2:
            if self.image is not None:
                self.image = p
                return
            self.image = p
            p = None
        if self.queue.full():
            if self.queue.get_nowait() is None:
                self.image = None
        self.queue.put_nowait(p)

    async def send(self, ws):
        while True:
            p = await self.queue.get()
            if p is None:
                p = self.image
                self.image = None
            if p:
                await ws.send_bytes(p.raw)


class IPC:
    def __init__(self, path, owner):
        self.path = path
        self.owner = owner
        self.writer = None
        self.task = None

    async def start(self):
        p = self.path
        if p.exists():
            if not p.is_socket() or p.stat().st_uid != os.getuid():
                raise ValueError("Unsafe socket path")
            with socket.socket(socket.AF_UNIX) as probe:
                try:
                    probe.connect(str(p))
                except ConnectionRefusedError:
                    p.unlink()
                else:
                    raise ValueError("Socket already active")
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.bind(str(p))
        os.chmod(p, 0o600)
        self.server = await asyncio.start_unix_server(self.handle, sock=sock)

    async def close(self):
        self.server.close()
        await self.server.wait_closed()
        if self.writer:
            self.writer.close()
            await self.task
        self.path.unlink(missing_ok=True)

    async def handle(self, r, w):
        if self.writer:
            w.close()
            return
        self.writer = w
        self.task = asyncio.current_task()
        try:
            first = await asyncio.wait_for(read(r), 5)
            if first.kind != 1:
                raise ValueError("Expected handshake")
            await self.owner.connect(first)
            while True:
                await self.owner.packet(await read(r))
        except (asyncio.IncompleteReadError, ConnectionError):
            pass
        except Exception as e:
            self.owner.logs(str(e), "ERROR")
        finally:
            self.writer = None
            w.close()
            self.owner.disconnect()
