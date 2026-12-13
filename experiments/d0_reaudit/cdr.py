"""Minimal CDR1 readers for the exact ROS message types used in the audit.
No ROS imports, pickle, code evaluation, or hard-coded byte offsets.
"""
from dataclasses import dataclass
import struct
import numpy as np

class CDR:
    def __init__(self, raw):
        self.raw = memoryview(raw)
        if bytes(self.raw[:4]) not in (b"\x00\x01\x00\x00", b"\x00\x00\x00\x00"):
            raise ValueError("only CDR1 encapsulation is supported")
        self.order = "<" if self.raw[1] == 1 else ">"
        self.pos = 4

    def align(self, n):
        self.pos += (-(self.pos - 4)) % n

    def scalar(self, kind, alignment=None):
        n = struct.calcsize(kind)
        self.align(alignment or n)
        if self.pos+n > len(self.raw):
            raise ValueError("truncated CDR scalar")
        value = struct.unpack_from(self.order+kind, self.raw, self.pos)[0]
        self.pos += n
        return value

    def array(self, kind, count):
        return np.array([self.scalar(kind) for _ in range(count)])

    def string(self):
        size = self.scalar("I")
        if size < 1 or self.pos+size > len(self.raw) or self.raw[self.pos+size-1] != 0:
            raise ValueError("invalid CDR string")
        value = bytes(self.raw[self.pos:self.pos+size-1]).decode()
        self.pos += size
        return value

    def header(self):
        sec, nanosec = self.scalar("i"), self.scalar("I")
        if not 0 <= nanosec < 10**9:
            raise ValueError("invalid timestamp")
        return sec*10**9+nanosec, self.string()

def header_ns(raw):
    return CDR(raw).header()[0]

def image(raw):
    r = CDR(raw)
    stamp, frame = r.header()
    height, width, encoding = r.scalar("I"), r.scalar("I"), r.string()
    endian, step, size = r.scalar("B"), r.scalar("I"), r.scalar("I")
    if size != height*step or r.pos+size != len(r.raw):
        raise ValueError("image dimensions/length mismatch")
    kinds = {"rgb8": (np.dtype("u1"), 3), "bgr8": (np.dtype("u1"), 3),
             "16UC1": (np.dtype(">u2" if endian else "<u2"), 1),
             "32FC1": (np.dtype(">f4" if endian else "<f4"), 1)}
    if encoding not in kinds:
        raise ValueError("unsupported image encoding")
    dtype, channels = kinds[encoding]
    row_size = width*channels*dtype.itemsize
    if width < 1 or height < 1 or step < row_size:
        raise ValueError("invalid row stride")
    rows = np.frombuffer(r.raw[r.pos:], dtype=np.uint8).reshape(height, step)
    packed = rows[:, :row_size].copy().view(dtype)
    values = packed.reshape(height, width, channels) if channels == 3 else packed.reshape(height, width)
    return {"stamp_ns": stamp, "frame_id": frame, "encoding": encoding, "pixels": values,
            "step": step, "height": height, "width": width}

def odometry(raw):
    r = CDR(raw)
    stamp, frame = r.header()
    child = r.string()
    position, quat = r.array("d", 3), r.array("d", 4)
    pose_cov = r.array("d", 36)
    velocity, angular = r.array("d", 3), r.array("d", 3)
    twist_cov = r.array("d", 36)
    if r.pos != len(r.raw):
        raise ValueError("unexpected odometry trailing data")
    if not np.isfinite(np.r_[position, quat, velocity, angular]).all() or np.linalg.norm(quat) < 1e-9:
        raise ValueError("invalid pose")
    return {"stamp_ns": stamp, "frame_id": frame, "child_frame_id": child,
            "position": position, "quaternion_xyzw": quat, "velocity": velocity,
            "angular_velocity": angular, "pose_covariance": pose_cov.reshape(6, 6),
            "twist_covariance": twist_cov.reshape(6, 6)}
