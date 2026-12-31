"""Real C++ producer interop and reconnect test. Pass the built probe binary."""

import asyncio
import subprocess
import sys
import tempfile
from pathlib import Path

from daemon.daemon_config import ROOT
from daemon.protocol import read


async def main(binary):
    with tempfile.TemporaryDirectory(dir="/tmp") as tmp:
        path = Path(tmp) / "socket"
        config = Path(tmp) / "config.yaml"
        config.write_text(
            (ROOT / "adapters/ne_vision_reality/config/config.yaml")
            .read_text()
            .replace("/tmp/ne_vision_debug.sock", str(path))
        )
        proc = subprocess.Popen([binary, config])
        queue = asyncio.Queue()

        async def handle(r, w):
            packets = {}
            try:
                while not {1, 2, 3, 5, 6, 7}.issubset(packets):  # [AI实现]
                    p = await read(r)
                    packets[p.kind] = p
                await queue.put(packets)
            finally:
                w.close()
                await w.wait_closed()

        try:
            await asyncio.sleep(0.15)
            async with await asyncio.start_unix_server(handle, path=path):
                for _ in range(2):
                    d = await asyncio.wait_for(queue.get(), 3)
                    print("NVDB", sorted(d), d[1].payload()["session_id"])
                    assert d[1].wall and d[2].payload().startswith(b"\xff\xd8")
                    assert d[3].payload()["armors"][0]["center"] == [15, 8.5]
                    # === [AI实现] 开始 ===
                    aim = d[5].payload()
                    assert d[2].stamp == d[5].stamp == int(d[6].payload()["cap_stamp"])
                    assert aim["impact_point"] == [2, .1, -.2]
                    assert aim["imu_quat"] == [1, 0, 0, 0]
                    assert aim["small_yaw_offset"] == [.1, 0, 0]
                    assert aim["imm_phase"] == 1
                    assert [aim[f"imm_mu{i}"] for i in range(3)] == [0.5, 0.25, 0.25]
                    assert aim["model_nis"] == 7.5 and aim["motion_cov_std"] == 0.012
                    # === [AI实现] 结束 ===
                    assert d[6].payload()["yaw_left_offset"] is None
                    assert int(d[6].payload()["control_stamp"]) == d[6].stamp
                    assert d[6].stamp - d[7].stamp == 6000000
                    assert d[3].stamp == d[7].stamp + 1000000
        finally:
            assert proc.wait(timeout=5) == 0


if __name__ == "__main__":
    asyncio.run(main(sys.argv[1]))
