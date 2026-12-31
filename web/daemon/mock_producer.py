"""Synthetic NVDB stream, no camera or hardware libraries."""

import asyncio
import math
import sys
import time
import uuid
from pathlib import Path

from .protocol import encode


def samples(t, s):
    y = 0.35 * math.sin(s)
    yaw = 0.2 * math.sin(s)
    x = 480 - 140 * y
    q = [0.5, -0.5, 0.5, -0.5]
    tf = dict(t=[0, 0, 0], q=q)
    obs = dict(t=[4, y, 0.1], q=[1, 0, 0, 0], yaw=0)
    yield encode(
        7,
        t - 1_000_000,
        dict(
            quat=[1, 0, 0, 0], gyro=[0, 0, 0], yaw=0, pitch=0, yaw_rate=0, pitch_rate=0
        ),
    )
    yield encode(8, t, dict(our_color="B", bullet_speed=20))
    yield encode(
        3,
        t,
        dict(
            our_color="B",
            frame_w=960,
            frame_h=540,
            armors=[
                dict(
                    armor_id="1",
                    armor_color="R",
                    LT=[x - 17, 251],
                    RT=[x + 17, 251],
                    LB=[x - 17, 261],
                    RB=[x + 17, 261],
                    center=[x, 256],
                )
            ],
        ),
    )
    yield encode(
        4, t, dict(imu_quat=[1, 0, 0, 0], gimbal_to_camera=tf, aim_id="1", armors=[obs])
    )
    yield encode(
        5,
        t,
        dict(
            # === [AI实现] 开始 ===
            # 合成同帧三维点；控制参考故意晚于图像，覆盖直播和回放的配对。
            imu_quat=[1, 0, 0, 0],
            small_yaw_offset=[0, 0, 0],
            impact_point=[4, .4, -.2],
            impact_default_range=False,
            # === [AI实现] 结束 ===
            has_target=True,
            armor_id="1",
            model_dis=math.hypot(4.25, y),
            model_yaw=yaw,
            model_omega=0.2 * math.cos(s),
            r1=0.25,
            r2=0.25,
            z1=0.1,
            z2=0.18,
            z3=0,
            all_armors=[
                [
                    4.25 - 0.25 * math.cos(a),
                    y - 0.25 * math.sin(a),
                    0.1 + 0.08 * (i % 2),
                    a,
                ]
                for i, a in enumerate(yaw + j * math.pi / 2 for j in range(4))
            ],
        ),
    )
    yield encode(
        6,
        t + 20_000_000,  # [AI实现]
        dict(
            valid=True,
            armor_id="1",
            cap_stamp=str(t),
            control_stamp=str(t + 20_000_000),  # [AI实现]
            yaw_ref=y / 4,
            pitch_ref=-0.025,
            yaw_des=y / 4 + 0.005,
            pitch_des=-0.03,
            yaw_v_ref=0.0875 * math.cos(s),
            pitch_v_ref=0,
            yaw_left_offset=0.03,
            yaw_right_offset=0.03,
            pitch_down_offset=0.015,
            pitch_up_offset=0.015,
        ),
    )
    yield encode(
        9,
        t,
        dict(
            entries=[
                dict(name="Mock camera", last_ms=1.2, avg_ms=1.3, last_hz=20, avg_hz=20)
            ]
        ),
    )


async def run(path, frames=0):
    _, w = await asyncio.open_unix_connection(path)
    jpeg = Path(__file__).with_name("mock.jpg").read_bytes()
    meta = dict(
        session_id=uuid.uuid4().hex,
        adapter="DEMO",
        camera_matrix=[560, 560, 480, 270],
        dist_coeffs=[0] * 5,
        dims={"large": [0.225, 0.055]},
        gimbal_to_camera=dict(t=[0] * 3, q=[0.5, -0.5, 0.5, -0.5]),
    )
    i = 0
    try:
        while not frames or i < frames:
            t = time.monotonic_ns()
            if i % 60 == 0:
                w.write(encode(1, t, meta, time.time_ns() // 1000000).raw)
            if i % 20 == 0:
                w.write(
                    encode(10, t, dict(level="INFO", text=f"Synthetic frame {i}")).raw
                )
            for p in samples(t, i / 20):
                w.write(p.raw)
            w.write(encode(2, t, jpeg).raw)
            await w.drain()
            i += 1
            await asyncio.sleep(0.05)
    finally:
        w.close()
        await w.wait_closed()


if __name__ == "__main__":
    asyncio.run(run(sys.argv[1] if len(sys.argv) > 1 else "/tmp/ne_vision_debug.sock"))
