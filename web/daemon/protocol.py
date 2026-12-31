import json
import struct
from dataclasses import dataclass
from enum import IntEnum

HEADER = struct.Struct("<4sHHQQI")
INDEX = struct.Struct("<QHQI")
MAX = 16 * 1024 * 1024


class Type(IntEnum):
    SESSION_META = 1
    IMAGE_JPEG = 2
    ARMORS_2D = 3
    ARMORS_3D = 4
    AIM_STATE = 5
    CONTROL_REF = 6
    IMU = 7
    ROBOT_STATE = 8
    PROFILER = 9
    LOG = 10


def header(buf):
    magic, v, k, t, w, n = HEADER.unpack(buf)
    if magic != b"NVDB" or v != 1 or n > MAX:
        raise ValueError("Invalid NVDB header")
    return Type(k), t, w, n


@dataclass(frozen=True)
class Packet:
    kind: Type
    stamp: int
    wall: int
    raw: bytes

    def payload(self):
        data = self.raw[HEADER.size :]
        if self.kind == Type.IMAGE_JPEG:
            return data
        j = json.loads(data, parse_constant=reject)
        if not isinstance(j, dict):
            raise ValueError("Expected object")
        return j


def reject(x):
    raise ValueError(x)


def decode(raw):
    k, t, w, n = header(raw[: HEADER.size])
    if n + HEADER.size != len(raw):
        raise ValueError("Bad length")
    return Packet(k, t, w, raw)


def encode(k, t, body, w=0):
    if not isinstance(body, bytes):
        body = json.dumps(body, allow_nan=False, separators=(",", ":")).encode()
    return decode(HEADER.pack(b"NVDB", 1, k, t, w, len(body)) + body)


async def read(reader):
    h = await reader.readexactly(HEADER.size)
    k, t, w, n = header(h)
    return Packet(k, t, w, h + await reader.readexactly(n))
