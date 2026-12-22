"""Shared .bcnr v1, .bcn1 v1, and JSON-line track I/O helpers (048 T004).

Byte-exact codec matching firmware/beacon-receiver/src/core/container.c and
record.c. Enforces Constitution V fail-loud version checking on every read.
"""

from __future__ import annotations

import json
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import BinaryIO, Iterator

import numpy as np

BCN_CONTAINER_MAGIC = 0x42434E52  # "BCNR"
BCN_CONTAINER_FORMAT_VERSION = 1
BCN_CONTAINER_HEADER_BYTES = 52
BCN_FRAME_HEADER_BYTES = 40

BCN_MODE_CONTINUOUS = 0
BCN_MODE_RING = 1
BCN_MODE_BURST = 2

BCN_RECORD_MAGIC = 0x42434E31  # "BCN1"
BCN_RECORD_FORMAT_VERSION = 1
BCN_RECORD_HEADER_BYTES = 64
BCN_MAX_TRACKS = 16
BCN_TRACK_BYTES = 48

_CONTAINER_HDR = struct.Struct("<IHHHHHHIQQQII")  # 52 B exact
_FRAME_HDR = struct.Struct("<IIQIHHQII")          # 40 B exact
_REC_HDR = struct.Struct("<IHHQIIBBHiQQQII")      # 64 B exact
_TRACK_STRUCT = struct.Struct("<iiiiiiIHHHHHHHBBBBH")  # 48 B exact

assert _CONTAINER_HDR.size == BCN_CONTAINER_HEADER_BYTES
assert _FRAME_HDR.size == BCN_FRAME_HEADER_BYTES
assert _REC_HDR.size == BCN_RECORD_HEADER_BYTES
assert _TRACK_STRUCT.size == BCN_TRACK_BYTES


@dataclass(frozen=True)
class BcnrHeader:
    width: int
    height: int
    bits_per_pixel: int = 8
    sensor_mode: int = 0
    nominal_fps: int = 288
    start_t_us: int = 0
    build_id: int = 0
    config_hash: int = 0
    mode: int = BCN_MODE_CONTINUOUS
    format_version: int = BCN_CONTAINER_FORMAT_VERSION
    header_bytes: int = BCN_CONTAINER_HEADER_BYTES
    magic: int = BCN_CONTAINER_MAGIC


@dataclass(frozen=True)
class BcnrFrameHeader:
    record_bytes: int
    seq: int
    t_us: int
    exposure_us: int
    gain_q8: int
    flags: int = 0
    inav_t_us: int = 0
    inav_read_age_us: int = 0
    gps_time_ms: int = 0


def encode_container_header(h: BcnrHeader) -> bytes:
    return _CONTAINER_HDR.pack(
        h.magic,
        h.format_version,
        h.header_bytes,
        h.width,
        h.height,
        h.bits_per_pixel,
        h.sensor_mode,
        h.nominal_fps,
        h.start_t_us,
        h.build_id,
        h.config_hash,
        h.mode,
        0,
    )


def decode_container_header(buf: bytes) -> BcnrHeader:
    if len(buf) != BCN_CONTAINER_HEADER_BYTES:
        raise ValueError(
            f"bcnr header truncated: got {len(buf)} bytes, expected {BCN_CONTAINER_HEADER_BYTES}"
        )
    (
        magic,
        fmt_ver,
        hdr_bytes,
        width,
        height,
        bpp,
        sensor_mode,
        fps,
        start_t_us,
        build_id,
        cfg_hash,
        mode,
        _res,
    ) = _CONTAINER_HDR.unpack(buf)
    if magic != BCN_CONTAINER_MAGIC:
        raise ValueError(
            f"bcnr bad magic 0x{magic:08X} (expected 0x{BCN_CONTAINER_MAGIC:08X} 'BCNR')"
        )
    if fmt_ver != BCN_CONTAINER_FORMAT_VERSION:
        raise ValueError(
            f"bcnr format_version {fmt_ver} unsupported; this reader implements version "
            f"{BCN_CONTAINER_FORMAT_VERSION} (Constitution V: fail-loud)"
        )
    if hdr_bytes != BCN_CONTAINER_HEADER_BYTES:
        raise ValueError(
            f"bcnr header_bytes {hdr_bytes} does not match version {fmt_ver} "
            f"expected {BCN_CONTAINER_HEADER_BYTES}"
        )
    if bpp != 8:
        raise ValueError(f"bcnr bits_per_pixel {bpp} unsupported (only 8 supported)")
    if width == 0 or height == 0:
        raise ValueError(f"bcnr degenerate geometry {width}x{height}")
    return BcnrHeader(
        width=width,
        height=height,
        bits_per_pixel=bpp,
        sensor_mode=sensor_mode,
        nominal_fps=fps,
        start_t_us=start_t_us,
        build_id=build_id,
        config_hash=cfg_hash,
        mode=mode,
        format_version=fmt_ver,
        header_bytes=hdr_bytes,
        magic=magic,
    )


def encode_frame_header(fh: BcnrFrameHeader) -> bytes:
    return _FRAME_HDR.pack(
        fh.record_bytes,
        fh.seq,
        fh.t_us,
        fh.exposure_us,
        fh.gain_q8,
        fh.flags,
        fh.inav_t_us,
        fh.inav_read_age_us,
        fh.gps_time_ms,
    )


def decode_frame_header(buf: bytes) -> BcnrFrameHeader:
    if len(buf) != BCN_FRAME_HEADER_BYTES:
        raise ValueError(
            f"bcnr frame header truncated: got {len(buf)} bytes, expected {BCN_FRAME_HEADER_BYTES}"
        )
    return BcnrFrameHeader(*_FRAME_HDR.unpack(buf))


def read_bcnr_header(path: str | Path) -> BcnrHeader:
    with open(path, "rb") as f:
        return decode_container_header(f.read(BCN_CONTAINER_HEADER_BYTES))


def iter_bcnr_frames(
    path: str | Path,
    *,
    max_frames: int | None = None,
    start_frame: int = 0,
    downsample_to_320x200: bool = False,
) -> Iterator[tuple[BcnrHeader, BcnrFrameHeader, np.ndarray]]:
    """Stream frames from a .bcnr v1 file as contiguous uint8 (H, W) arrays."""
    with open(path, "rb") as f:
        hdr = decode_container_header(f.read(BCN_CONTAINER_HEADER_BYTES))
        expected_payload = hdr.width * hdr.height
        idx = 0
        yielded = 0
        while True:
            fh_raw = f.read(BCN_FRAME_HEADER_BYTES)
            if not fh_raw:
                break
            if len(fh_raw) != BCN_FRAME_HEADER_BYTES:
                break
            fh = decode_frame_header(fh_raw)
            payload_len = fh.record_bytes - BCN_FRAME_HEADER_BYTES
            if payload_len < expected_payload:
                raise ValueError(
                    f"bcnr frame seq={fh.seq} payload {payload_len} < expected {expected_payload}"
                )
            if idx < start_frame:
                f.seek(payload_len, 1)
                idx += 1
                continue
            raw = f.read(payload_len)
            if len(raw) != payload_len:
                break
            # Strip row stride padding if payload_len > width * height
            if payload_len == expected_payload:
                img = np.frombuffer(raw, dtype=np.uint8).reshape(hdr.height, hdr.width)
            else:
                stride = payload_len // hdr.height
                img = np.frombuffer(raw, dtype=np.uint8).reshape(hdr.height, stride)[
                    :, : hdr.width
                ].copy()
            if downsample_to_320x200 and (hdr.width, hdr.height) == (640, 400):
                img = downsample_2x2_u8(img)
            yield hdr, fh, img
            idx += 1
            yielded += 1
            if max_frames is not None and yielded >= max_frames:
                break


def downsample_2x2_u8(img: np.ndarray) -> np.ndarray:
    """Deterministic 2x2 box average (640x400 -> 320x200) matching PiSP downscale."""
    h, w = img.shape
    if (h % 2) != 0 or (w % 2) != 0:
        raise ValueError(f"downsample_2x2_u8 requires even dimensions, got {w}x{h}")
    u16 = img.astype(np.uint16).reshape(h // 2, 2, w // 2, 2)
    return ((u16.sum(axis=(1, 3)) + 2) >> 2).astype(np.uint8)


class BcnrWriter:
    """Deterministic .bcnr v1 writer stripping any row stride padding."""

    def __init__(self, path: str | Path, header: BcnrHeader) -> None:
        self.path = Path(path)
        self.header = header
        self._fp: BinaryIO | None = None

    def __enter__(self) -> "BcnrWriter":
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = open(self.path, "wb")
        self._fp.write(encode_container_header(self.header))
        return self

    def write_frame(
        self,
        img: np.ndarray,
        *,
        seq: int,
        t_us: int,
        exposure_us: int,
        gain_q8: int = 256,
        flags: int = 0,
        inav_t_us: int = 0,
        inav_read_age_us: int = 0,
        gps_time_ms: int = 0,
    ) -> None:
        if self._fp is None:
            raise RuntimeError("BcnrWriter is not open")
        if img.dtype != np.uint8:
            raise ValueError(f"Expected uint8 frame, got {img.dtype}")
        if img.shape != (self.header.height, self.header.width):
            raise ValueError(
                f"Frame shape {img.shape} != header ({self.header.height}, {self.header.width})"
            )
        payload = np.ascontiguousarray(img).tobytes()
        fh = BcnrFrameHeader(
            record_bytes=BCN_FRAME_HEADER_BYTES + len(payload),
            seq=seq,
            t_us=t_us,
            exposure_us=exposure_us,
            gain_q8=gain_q8,
            flags=flags,
            inav_t_us=inav_t_us,
            inav_read_age_us=inav_read_age_us,
            gps_time_ms=gps_time_ms,
        )
        self._fp.write(encode_frame_header(fh))
        self._fp.write(payload)

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._fp is not None:
            self._fp.close()
            self._fp = None


def parse_json_track_lines(text: str) -> list[dict]:
    """Parse `beacon_trackd --emit json:-` JSONL stdout into normalized tick dicts."""
    records: list[dict] = []
    for line in text.splitlines():
        s = line.strip()
        if not s or not s.startswith("{"):
            continue
        obj = json.loads(s)
        if "tracks" not in obj or "t_us" not in obj:
            continue
        records.append(obj)
    return records


def read_bcn1_records(path: str | Path) -> list[dict]:
    """Read binary .bcn1 v1 records into the same dict shape as JSONL output."""
    rec_size = BCN_RECORD_HEADER_BYTES + BCN_MAX_TRACKS * BCN_TRACK_BYTES
    out: list[dict] = []
    with open(path, "rb") as f:
        while True:
            raw = f.read(rec_size)
            if not raw:
                break
            if len(raw) != rec_size:
                raise ValueError(f"bcn1 truncated record: {len(raw)} != {rec_size} bytes")
            (
                magic,
                fmt_ver,
                hdr_bytes,
                t_us,
                seq,
                tick_index,
                n_tracks,
                n_slots_used,
                _res,
                deadline_margin_us,
                build_id,
                config_hash,
                inav_t_us,
                inav_read_age_us,
                gps_time_ms,
            ) = _REC_HDR.unpack(raw[:BCN_RECORD_HEADER_BYTES])
            if magic != BCN_RECORD_MAGIC:
                raise ValueError(
                    f"bcn1 bad magic 0x{magic:08X} (expected 0x{BCN_RECORD_MAGIC:08X})"
                )
            if fmt_ver != BCN_RECORD_FORMAT_VERSION:
                raise ValueError(
                    f"bcn1 format_version {fmt_ver} unsupported; reader implements "
                    f"{BCN_RECORD_FORMAT_VERSION}"
                )
            tracks = []
            for i in range(n_tracks):
                off = BCN_RECORD_HEADER_BYTES + i * BCN_TRACK_BYTES
                (
                    x, y, vx, vy, xp, yp, chip_hz, cep, q, lh, extent, scint,
                    flags, age_ms, code_id, chip_phase, t_int, scale, _pad
                ) = _TRACK_STRUCT.unpack(raw[off : off + BCN_TRACK_BYTES])
                tracks.append(
                    {
                        "code": "A" if code_id == 0 else "B",
                        "code_id": code_id,
                        "x": x / 256.0,
                        "y": y / 256.0,
                        "vx": vx / 256.0,
                        "vy": vy / 256.0,
                        "xp": xp / 256.0,
                        "yp": yp / 256.0,
                        "cep": cep / 256.0,
                        "q": q / 256.0,
                        "lh": lh / 256.0,
                        "chip_hz": chip_hz / 256.0,
                        "phase": chip_phase,
                        "scale": scale,
                        "tint": t_int,
                        "age_ms": age_ms,
                        "flags": flags,
                    }
                )
            out.append(
                {
                    "t_us": t_us,
                    "seq": seq,
                    "tick": tick_index,
                    "n": n_tracks,
                    "slots": n_slots_used,
                    "deadline_us": deadline_margin_us,
                    "build_id": build_id,
                    "config_hash": config_hash,
                    "tracks": tracks,
                }
            )
    return out
