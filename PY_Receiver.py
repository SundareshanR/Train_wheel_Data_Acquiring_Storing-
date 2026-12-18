#!/usr/bin/env python3
"""FRDM-i.MX93 AD7616 receiver with date-nested TrCount storage, auto-pruning, selectable channel pairs, and GPIO P1/P2 trigger sessions (v11).

v11 (based on v10):
- Date-nested session storage:
      <output_dir>/<YYYY>/<MonthName>/<DD>/TrCount<N>/
- ad7616_data.csv : combined timing + active ADC channels
- P1.csv          : GPIO_IO21 falling->rising pulse statistics
- P2.csv          : GPIO_IO20 falling->rising pulse statistics
    Default base folder: /opt/ADC_Samples
- Storage monitoring & chronological oldest-train pruning:
    Checks free space via shutil.disk_usage() against --min-free-gb (default 3.5 GB).
    When below threshold, deletes only the files inside the oldest non-empty
    TrCount<N> folder chronologically (Year -> MonthName -> Day -> TrCount<N>),
    leaving all date and TrCount directories intact, and never touches the
    currently active session folder.
- Unified config.json support:
    Auto-loads config.json from the script's directory (or from --config <path>)
    for all Linux receiver, storage, and M33 parameters. Any explicit CLI --flag
    overrides the corresponding value in config.json.
- Matches M33 firmware main_ad7616_shared_ddr_all_channel_v9_lpspi3.c.
"""
from __future__ import annotations

import argparse
import datetime as dt
import fcntl
import glob
import json
import math
import logging
import mmap
import os
import pathlib
import re
import select
import shutil
import signal
import struct
import sys
import threading
import time
import zlib
from typing import Callable, Optional
from dataclasses import dataclass

try:
    import numpy as np
    import pandas as pd
except ImportError as exc:
    raise SystemExit(
        "NumPy and Pandas are required. Install them with the board's package "
        "manager or pip, then check: python3 -c 'import numpy, pandas; print(numpy.__version__, pandas.__version__)'"
    ) from exc

# ---------------------------------------------------------------------------
# Shared wire protocol (must match main_ad7616_shared_ddr_all_channel_v9_lpspi3.c)
# ---------------------------------------------------------------------------
MAGIC = 0x474C4F47  # GLOG
MSG_HELLO = 3
MSG_TIME_SYNC_REQ = 4
MSG_TIME_SYNC_RESP = 5
MSG_STOP = 6
MSG_STOP_ACK = 7
MSG_BUFFER_READY = 8
MSG_BUFFER_RELEASE = 9
MSG_CONFIG_SET = 10
MSG_CONFIG_ACK = 11
MSG_SESSION_START = 12
MSG_SESSION_END = 13
MSG_PULSE_DATA = 14

CFG_VERSION = 2
CFG_FLAG_QUIET_CAPTURE = 1 << 0
CFG_STATUS_NAMES = {
    0: "OK",
    1: "ERR_BUSY (capture active)",
    2: "ERR_VERSION",
    3: "ERR_PAIRS (must be 1..8)",
    4: "ERR_RANGE (must be 2500, 5000, or 10000 mV)",
    5: "ERR_OVERSAMPLING (must be 0, 2, 4, 8, 16, 32, 64, or 128)",
    6: "ERR_SAMPLE_RATE (must be 0..100000 Hz)",
    7: "ERR_SPI_BAUD (must be 1000000..12000000 Hz)",
    8: "ERR_CAPTURE_MODE (must be 0=cpu or 1=dma)",
    9: "ERR_BUFFER_RECORDS (must be 1..200000)",
    10: "ERR_INACTIVITY_MS (must be 0 or 100..60000)",
    11: "ERR_HARDWARE (AD7616 setup failed)",
    12: "ERR_CHANNEL_MAP (must be 1..8 unique pairs from 0..7)",
}

HEADER = struct.Struct("<9I")
TIME_SYNC = struct.Struct("<QQI")
CONFIG_STRUCT = struct.Struct("<11I")
SESSION_START_PAYLOAD = struct.Struct("<Q")
PULSE_RECORD = struct.Struct("<IIQQ")
CONTROL = struct.Struct("<8I")
CHANNEL_PAIRS = 8
DEFAULT_SELECTED_PAIRS = tuple(range(CHANNEL_PAIRS))


def encode_channel_map(selected_pairs: tuple[int, ...] | list[int]) -> int:
    pairs = tuple(int(p) for p in selected_pairs)
    if not (1 <= len(pairs) <= CHANNEL_PAIRS):
        raise ValueError(f"Must select 1..{CHANNEL_PAIRS} pairs, got {len(pairs)}")
    seen: set[int] = set()
    channel_map = 0
    for slot, pair_id in enumerate(pairs):
        if not (0 <= pair_id < CHANNEL_PAIRS):
            raise ValueError(f"Channel pair index must be 0..{CHANNEL_PAIRS - 1}, got {pair_id}")
        if pair_id in seen:
            raise ValueError(f"Duplicate channel pair {pair_id} is not allowed; pairs must be unique")
        seen.add(pair_id)
        channel_map |= (pair_id << (4 * slot))
    return channel_map


def decode_channel_map(channel_pairs: int, channel_map: int) -> tuple[int, ...]:
    if not (1 <= channel_pairs <= CHANNEL_PAIRS):
        raise ValueError(f"channel_pairs must be 1..{CHANNEL_PAIRS}, got {channel_pairs}")
    pairs: list[int] = []
    seen: set[int] = set()
    for slot in range(channel_pairs):
        pair_id = (channel_map >> (4 * slot)) & 0xF
        if not (0 <= pair_id < CHANNEL_PAIRS):
            raise ValueError(f"Invalid pair index {pair_id} in channel_map slot {slot}")
        if pair_id in seen:
            raise ValueError(f"Duplicate pair index {pair_id} in channel_map")
        seen.add(pair_id)
        pairs.append(pair_id)
    for slot in range(channel_pairs, CHANNEL_PAIRS):
        if ((channel_map >> (4 * slot)) & 0xF) != 0:
            raise ValueError(f"Non-zero unused channel_map slot {slot}")
    return tuple(pairs)


def parse_channels_arg(raw: str | list[int]) -> tuple[int, ...]:
    if isinstance(raw, (list, tuple)):
        items = [int(x) for x in raw]
    else:
        tokens = [tok.strip() for tok in str(raw).split(",") if tok.strip() != ""]
        if not tokens:
            raise ValueError("--channels must specify at least one pair index (0..7)")
        try:
            items = [int(tok) for tok in tokens]
        except ValueError as exc:
            raise ValueError(f"Invalid --channels value {raw!r}: expected comma-separated integers 0..7") from exc
    encode_channel_map(items)
    return tuple(items)


DEFAULT_CHANNEL_MAP = encode_channel_map(DEFAULT_SELECTED_PAIRS)


def channel_names_for_selection(selected_pairs: tuple[int, ...]) -> tuple[str, ...]:
    encode_channel_map(selected_pairs)
    return tuple(f"{side}{pair}" for pair in selected_pairs for side in ("A", "B"))


def slot_field_names_for_count(pair_count: int) -> tuple[str, ...]:
    if not (1 <= pair_count <= CHANNEL_PAIRS):
        raise ValueError(f"pair_count must be 1..{CHANNEL_PAIRS}, got {pair_count}")
    return tuple(f"slot{slot}_{side}" for slot in range(pair_count) for side in ("a", "b"))


PULSE_COLUMNS = ("index", "starttime", "endtime", "difference", "IST sttime", "ISTendtime")


def combined_adc_columns_for_selection(selected_pairs: tuple[int, ...]) -> tuple[str, ...]:
    return PULSE_COLUMNS + ("t", "dt") + channel_names_for_selection(selected_pairs)


ALL_SLOT_FIELDS = slot_field_names_for_count(CHANNEL_PAIRS)
RECORD = struct.Struct("<QQ16h")
RECORD_DTYPE = np.dtype(
    [("start_timestamp", "<u8"), ("end_timestamp", "<u8")] +
    [(field, "<i2") for field in ALL_SLOT_FIELDS],
    align=False)

assert HEADER.size == 36
assert TIME_SYNC.size == 20
assert CONFIG_STRUCT.size == 44
assert SESSION_START_PAYLOAD.size == 8
assert PULSE_RECORD.size == 24
assert RECORD.size == RECORD_DTYPE.itemsize == 48
assert CONTROL.size == 32

CONTROL_MAGIC = 0x53444452  # SDDR
CONTROL_VERSION = 1
STATE_FREE = 0
STATE_FILLING = 1
STATE_READY = 2
STATE_READING = 3

CHANNEL_NAME = "rpmsg-openamp-demo-channel"
LINUX_ENDPOINT_ADDRESS = 31
M33_ENDPOINT_ADDRESS = 30
DEFAULT_CTRL = "/dev/rpmsg_ctrl1"
DEFAULT_DDR_BASE = 0xC0001000
BUFFER_COUNT = 4
RECORDS_PER_BUFFER = 200_000
RECORD_SIZE = RECORD.size
BUFFER_SIZE = RECORDS_PER_BUFFER * RECORD_SIZE
CONTROL_BYTES = 0x1000
DESCRIPTOR_SIZE = 64
DATA_OFFSET = CONTROL_BYTES
REGION_SIZE = CONTROL_BYTES + BUFFER_COUNT * BUFFER_SIZE

DEFAULT_CONFIG_FILENAME = "config.json"
DEFAULT_OUTPUT_DIR = "/opt/ADC_Samples"
DEFAULT_MIN_FREE_GB = 3.5
MAX_PRUNE_ITERATIONS = 200
DEFAULT_ADC_FILENAME = "ad7616_data.csv"
DEFAULT_P1_FILENAME = "P1.csv"
DEFAULT_P2_FILENAME = "P2.csv"
DEFAULT_CSV_CHUNK_ROWS = 250_000
CSV_BYTES_PER_RECORD_ESTIMATE = 360
DEFAULT_MIN_FREE_MIB = 128
DEFAULT_STOP_TIMEOUT = 1800.0
DEFAULT_ADC_INPUT_RANGE_MV = 5000
DEFAULT_SPI_BAUD_HZ = 12_000_000
DEFAULT_M33_INACTIVITY_MS = 5000
VALID_RANGES_MV = (2500, 5000, 10000)
VALID_OVERSAMPLING = (0, 1, 2, 4, 8, 16, 32, 64, 128)
IST_TZ = dt.timezone(dt.timedelta(hours=5, minutes=30), name="IST")
LOG = logging.getLogger("ad7616_shared_ddr_receiver")

# ---------------------------------------------------------------------------
# Date-nested TrCount storage & oldest-train pruning
# ---------------------------------------------------------------------------
MONTH_NAMES = (
    "January", "February", "March", "April", "May", "June",
    "July", "August", "September", "October", "November", "December",
)
YEAR_RE = re.compile(r"^(\d{4})$")
MONTH_RE = re.compile(r"^(" + "|".join(MONTH_NAMES) + r")$")
DAY_RE = re.compile(r"^(\d{1,2})$")
TRAIN_RE = re.compile(r"^TrCount(\d+)$")


def get_available_storage_gb(path: pathlib.Path) -> float:
    """Return available free storage in GiB for the filesystem containing path."""
    target = path
    while not target.exists() and target.parent != target:
        target = target.parent
    return shutil.disk_usage(target).free / (1024 ** 3)


def get_today_folder(base_dir: pathlib.Path, now: Optional[dt.datetime] = None) -> pathlib.Path:
    """Return <base_dir>/<YYYY>/<MonthName>/<DD> using IST wall clock."""
    current = now if now is not None else dt.datetime.now(IST_TZ)
    return base_dir / current.strftime("%Y") / current.strftime("%B") / current.strftime("%d")


def _matching_subdirs(folder: pathlib.Path, pattern: re.Pattern[str]) -> list[tuple[str, str]]:
    """Return list of (dir_name, group1) for subdirectories matching pattern."""
    matches: list[tuple[str, str]] = []
    if not folder.is_dir():
        return matches
    for entry in folder.iterdir():
        if entry.is_dir():
            m = pattern.match(entry.name)
            if m:
                matches.append((entry.name, m.group(1)))
    return matches


def allocate_next_train_folder(base_dir: pathlib.Path,
                               now: Optional[dt.datetime] = None) -> pathlib.Path:
    """Create and return the next <base_dir>/<YYYY>/<MonthName>/<DD>/TrCount<N> folder."""
    today_dir = get_today_folder(base_dir, now=now)
    today_dir.mkdir(parents=True, exist_ok=True)
    existing = _matching_subdirs(today_dir, TRAIN_RE)
    next_num = max((int(num) for _name, num in existing), default=0) + 1
    train_dir = today_dir / f"TrCount{next_num}"
    train_dir.mkdir(parents=True, exist_ok=True)
    return train_dir


def _folder_has_files(folder: pathlib.Path) -> bool:
    """Return True if folder contains at least one file (ignoring subdirectories)."""
    for entry in folder.iterdir():
        if entry.is_file() or entry.is_symlink():
            return True
    return False


def get_oldest_train_folder(base_dir: pathlib.Path,
                            exclude: Optional[pathlib.Path] = None) -> Optional[pathlib.Path]:
    """Return the chronologically oldest non-empty TrCount<N> folder under base_dir, or None."""
    if not base_dir.is_dir():
        return None
    exclude_resolved = exclude.resolve() if exclude is not None else None

    year_dirs = sorted(_matching_subdirs(base_dir, YEAR_RE), key=lambda x: int(x[1]))
    for year_name, _ in year_dirs:
        year_path = base_dir / year_name
        month_dirs = sorted(_matching_subdirs(year_path, MONTH_RE),
                            key=lambda x: MONTH_NAMES.index(x[1]))
        for month_name, _ in month_dirs:
            month_path = year_path / month_name
            day_dirs = sorted(_matching_subdirs(month_path, DAY_RE), key=lambda x: int(x[1]))
            for day_name, _ in day_dirs:
                day_path = month_path / day_name
                train_dirs = sorted(_matching_subdirs(day_path, TRAIN_RE), key=lambda x: int(x[1]))
                for train_name, _ in train_dirs:
                    candidate = day_path / train_name
                    if exclude_resolved is not None and candidate.resolve() == exclude_resolved:
                        continue
                    if not _folder_has_files(candidate):
                        continue
                    return candidate
    return None


def _delete_files_in_folder(folder: pathlib.Path) -> int:
    """Delete only files inside folder, preserving the folder and all parent directories."""
    deleted = 0
    for entry in folder.iterdir():
        if entry.is_file() or entry.is_symlink():
            entry.unlink()
            deleted += 1
    return deleted


def ensure_storage_available(
    base_dir: pathlib.Path,
    min_free_gb: float,
    exclude_dir: Optional[pathlib.Path] = None,
    max_deletions: int = MAX_PRUNE_ITERATIONS,
    free_gb_fn: Callable[[pathlib.Path], float] = get_available_storage_gb,
) -> float:
    """Ensure at least min_free_gb is available by deleting files inside oldest TrCount folders."""
    base_dir.mkdir(parents=True, exist_ok=True)
    available_gb = free_gb_fn(base_dir)
    if min_free_gb <= 0.0 or available_gb >= min_free_gb:
        return available_gb

    LOG.warning("Available storage %.2f GiB < %.2f GiB threshold; pruning files from oldest train folders in %s",
                available_gb, min_free_gb, base_dir)
    for _ in range(max_deletions):
        oldest = get_oldest_train_folder(base_dir, exclude=exclude_dir)
        if oldest is None:
            LOG.warning("No older non-empty TrCount folders left to prune in %s (free=%.2f GiB)",
                        base_dir, available_gb)
            break
        removed = _delete_files_in_folder(oldest)
        LOG.warning("Deleted %d file(s) inside oldest train folder (directories kept): %s", removed, oldest)
        available_gb = free_gb_fn(base_dir)
        LOG.info("Available storage after clearing %s: %.2f GiB", oldest.name, available_gb)
        if available_gb >= min_free_gb:
            break
    return available_gb


class ProtocolError(RuntimeError):
    pass


@dataclass(frozen=True)
class RuntimeConfig:
    version: int = CFG_VERSION
    channel_pairs: int = CHANNEL_PAIRS
    input_range_mv: int = DEFAULT_ADC_INPUT_RANGE_MV
    oversampling: int = 0
    sample_rate_hz: int = 0
    spi_baud_hz: int = DEFAULT_SPI_BAUD_HZ
    capture_mode: int = 1
    records_per_buffer: int = RECORDS_PER_BUFFER
    inactivity_timeout_ms: int = DEFAULT_M33_INACTIVITY_MS
    flags: int = CFG_FLAG_QUIET_CAPTURE
    channel_map: int = DEFAULT_CHANNEL_MAP

    @property
    def selected_pairs(self) -> tuple[int, ...]:
        return decode_channel_map(self.channel_pairs, self.channel_map)

    @property
    def input_range_volts(self) -> float:
        return self.input_range_mv / 1000.0

    @property
    def mode_name(self) -> str:
        return "dma" if self.capture_mode == 1 else "cpu"

    def validate(self) -> None:
        if self.version != CFG_VERSION:
            raise ValueError(f"Unsupported config version {self.version}")
        if not (1 <= self.channel_pairs <= CHANNEL_PAIRS):
            raise ValueError(f"channel_pairs must be 1..{CHANNEL_PAIRS}, got {self.channel_pairs}")
        decode_channel_map(self.channel_pairs, self.channel_map)
        if self.input_range_mv not in VALID_RANGES_MV:
            raise ValueError(f"input_range_mv must be one of {VALID_RANGES_MV}, got {self.input_range_mv}")
        if self.oversampling not in VALID_OVERSAMPLING:
            raise ValueError(f"oversampling must be one of {VALID_OVERSAMPLING}, got {self.oversampling}")
        if not (0 <= self.sample_rate_hz <= 100_000):
            raise ValueError(f"sample_rate_hz must be 0..100000, got {self.sample_rate_hz}")
        if not (1_000_000 <= self.spi_baud_hz <= 12_000_000):
            raise ValueError(f"spi_baud_hz must be 1000000..12000000, got {self.spi_baud_hz}")
        if self.capture_mode not in (0, 1):
            raise ValueError(f"capture_mode must be 0 (cpu) or 1 (dma), got {self.capture_mode}")
        if not (1 <= self.records_per_buffer <= RECORDS_PER_BUFFER):
            raise ValueError(f"records_per_buffer must be 1..{RECORDS_PER_BUFFER}, got {self.records_per_buffer}")
        if self.inactivity_timeout_ms != 0 and not (100 <= self.inactivity_timeout_ms <= 60_000):
            raise ValueError(f"inactivity_timeout_ms must be 0 or 100..60000, got {self.inactivity_timeout_ms}")

    def pack(self) -> bytes:
        return CONFIG_STRUCT.pack(
            self.version,
            self.channel_pairs,
            self.input_range_mv,
            self.oversampling,
            self.sample_rate_hz,
            self.spi_baud_hz,
            self.capture_mode,
            self.records_per_buffer,
            self.inactivity_timeout_ms,
            self.flags,
            self.channel_map,
        )

    @classmethod
    def unpack(cls, buf: bytes, offset: int = 0) -> "RuntimeConfig":
        return cls(*CONFIG_STRUCT.unpack_from(buf, offset))

    def summary(self) -> str:
        rate_str = "free-running" if self.sample_rate_hz == 0 else f"{self.sample_rate_hz} Hz"
        quiet = 1 if (self.flags & CFG_FLAG_QUIET_CAPTURE) else 0
        pair_list = ",".join(f"A{p}/B{p}" for p in self.selected_pairs)
        return (
            f"pairs={self.channel_pairs} [{pair_list}] "
            f"range=+/-{self.input_range_volts:g}V OSR={self.oversampling} rate={rate_str} "
            f"SPI={self.spi_baud_hz / 1e6:g}MHz mode={self.mode_name} "
            f"buf={self.records_per_buffer:,} m33_inact={self.inactivity_timeout_ms}ms quiet={quiet}"
        )


def control_packet(msg_type: int, batch_id: int = 0, buffer_id: int = 0,
                   total_buffers: int = 0, record_count: int = 0) -> bytes:
    return HEADER.pack(MAGIC, msg_type, batch_id, buffer_id, total_buffers,
                       record_count, 0, 0, 0)


def config_set_packet(cfg: RuntimeConfig) -> bytes:
    payload = cfg.pack()
    header_zero_crc = HEADER.pack(MAGIC, MSG_CONFIG_SET, 0, 0, 0, 0, len(payload), 0, 0)
    crc = zlib.crc32(header_zero_crc + payload) & 0xFFFFFFFF
    header = HEADER.pack(MAGIC, MSG_CONFIG_SET, 0, 0, 0, 0, len(payload), 0, crc)
    return header + payload


def parse_header(raw: bytes) -> tuple[int, ...]:
    if len(raw) < HEADER.size:
        raise ProtocolError(f"RPMsg message too short: {len(raw)} bytes")
    fields = HEADER.unpack_from(raw)
    if fields[0] != MAGIC:
        raise ProtocolError(f"Bad RPMsg magic 0x{fields[0]:08X}")
    return fields


def _verify_packet_crc(raw: bytes, expected_crc: int, label: str) -> None:
    packet = bytearray(raw)
    struct.pack_into("<I", packet, 32, 0)
    if (zlib.crc32(packet) & 0xFFFFFFFF) != expected_crc:
        raise ProtocolError(f"{label} CRC mismatch")


def parse_config_ack(raw: bytes) -> tuple[int, RuntimeConfig]:
    fields = parse_header(raw)
    if len(raw) != HEADER.size + CONFIG_STRUCT.size:
        raise ProtocolError(f"CONFIG_ACK length {len(raw)} is invalid")
    if fields[1] != MSG_CONFIG_ACK or fields[2:7] != (0, 0, 0, 0, CONFIG_STRUCT.size):
        raise ProtocolError("CONFIG_ACK header fields are invalid")
    _verify_packet_crc(raw, fields[8], "CONFIG_ACK")
    return fields[7], RuntimeConfig.unpack(raw, HEADER.size)


def parse_time_sync(raw: bytes) -> tuple[int, int, int]:
    fields = parse_header(raw)
    if len(raw) != HEADER.size + TIME_SYNC.size:
        raise ProtocolError(f"TIME_SYNC_RESP length {len(raw)} is invalid")
    if fields[1] != MSG_TIME_SYNC_RESP or fields[2:8] != (0, 0, 0, 0, TIME_SYNC.size, 0):
        raise ProtocolError("TIME_SYNC_RESP header fields are invalid")
    _verify_packet_crc(raw, fields[8], "TIME_SYNC_RESP")
    m33_us, dwt_cycles, dwt_hz = TIME_SYNC.unpack_from(raw, HEADER.size)
    if dwt_hz == 0:
        raise ProtocolError("M33 reported DWT clock frequency zero")
    return m33_us, dwt_cycles, dwt_hz


def parse_session_start(raw: bytes) -> tuple[int, int]:
    fields = parse_header(raw)
    if len(raw) != HEADER.size + SESSION_START_PAYLOAD.size:
        raise ProtocolError(f"SESSION_START length {len(raw)} is invalid")
    if fields[1] != MSG_SESSION_START or fields[6] != SESSION_START_PAYLOAD.size:
        raise ProtocolError("SESSION_START header fields are invalid")
    _verify_packet_crc(raw, fields[8], "SESSION_START")
    session_id = fields[2]
    (start_cycles,) = SESSION_START_PAYLOAD.unpack_from(raw, HEADER.size)
    return session_id, start_cycles


def parse_pulse_data(raw: bytes) -> tuple[int, list[tuple[int, int, int]]]:
    fields = parse_header(raw)
    if fields[1] != MSG_PULSE_DATA:
        raise ProtocolError(f"Expected PULSE_DATA, got {fields[1]}")
    session_id = fields[2]
    rec_count = fields[5]
    payload_len = fields[6]
    if rec_count <= 0 or payload_len != rec_count * PULSE_RECORD.size:
        raise ProtocolError(f"PULSE_DATA malformed count={rec_count} payload_len={payload_len}")
    if len(raw) != HEADER.size + payload_len:
        raise ProtocolError(f"PULSE_DATA length {len(raw)} != {HEADER.size + payload_len}")
    _verify_packet_crc(raw, fields[8], "PULSE_DATA")
    out: list[tuple[int, int, int]] = []
    offset = HEADER.size
    for _ in range(rec_count):
        pin_id, _res, start_c, end_c = PULSE_RECORD.unpack_from(raw, offset)
        offset += PULSE_RECORD.size
        out.append((pin_id, start_c, end_c))
    return session_id, out


class RpmsgCharTransport:
    """Create the Linux rpmsg_char endpoint for the existing M33 service."""
    ENDPOINT_INFO = struct.Struct("<32sII")
    CREATE_EPT_IOCTL = 0x4028B501

    def __init__(self, control_device: str, endpoint_device: Optional[str],
                 endpoint_timeout: float):
        self.control_device = control_device
        self.endpoint_device = endpoint_device
        self.endpoint_timeout = endpoint_timeout
        self.control_fd: Optional[int] = None
        self.endpoint_fd: Optional[int] = None
        self.poller: Optional[select.poll] = None

    @staticmethod
    def _endpoint_nodes() -> set[str]:
        return {p for p in glob.glob("/dev/rpmsg[0-9]*")
                if pathlib.Path(p).name.removeprefix("rpmsg").isdigit()}

    def open(self) -> str:
        if self.endpoint_device:
            endpoint_path = self.endpoint_device
        else:
            self.control_fd = os.open(self.control_device, os.O_RDWR | os.O_CLOEXEC)
            before = self._endpoint_nodes()
            info = self.ENDPOINT_INFO.pack(CHANNEL_NAME.encode("ascii"),
                                           LINUX_ENDPOINT_ADDRESS, M33_ENDPOINT_ADDRESS)
            try:
                fcntl.ioctl(self.control_fd, self.CREATE_EPT_IOCTL, info)
            except OSError as exc:
                raise RuntimeError(
                    f"Cannot create {CHANNEL_NAME} endpoint on {self.control_device}: {exc}. "
                    "Use the rpmsg_ctrl node associated with virtio1."
                ) from exc
            deadline = time.monotonic() + self.endpoint_timeout
            endpoint_path = ""
            while time.monotonic() < deadline:
                appeared = sorted(self._endpoint_nodes() - before)
                if len(appeared) == 1:
                    endpoint_path = appeared[0]
                    break
                if len(appeared) > 1:
                    raise RuntimeError(f"Multiple new RPMsg endpoints appeared: {appeared}")
                time.sleep(0.05)
            if not endpoint_path:
                raise TimeoutError("RPMsg endpoint creation succeeded but no /dev/rpmsgN appeared")

        self.endpoint_fd = os.open(endpoint_path, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
        self.poller = select.poll()
        self.poller.register(self.endpoint_fd,
                             select.POLLIN | select.POLLERR | select.POLLHUP | select.POLLNVAL)
        return endpoint_path

    def send(self, packet: bytes) -> None:
        if self.endpoint_fd is None:
            raise RuntimeError("RPMsg endpoint is not open")
        try:
            written = os.write(self.endpoint_fd, packet)
        except BlockingIOError:
            poller = select.poll()
            poller.register(self.endpoint_fd, select.POLLOUT | select.POLLERR | select.POLLHUP)
            events = poller.poll(1000)
            if not events or not (events[0][1] & select.POLLOUT):
                raise TimeoutError("RPMsg endpoint remained unavailable for writing")
            written = os.write(self.endpoint_fd, packet)
        if written != len(packet):
            raise OSError(f"Short RPMsg write: {written}/{len(packet)} bytes")

    def receive(self, timeout: float) -> Optional[bytes]:
        if self.endpoint_fd is None or self.poller is None:
            raise RuntimeError("RPMsg endpoint is not open")
        events = self.poller.poll(max(0, int(timeout * 1000)))
        if not events:
            return None
        mask = events[0][1]
        if mask & (select.POLLERR | select.POLLHUP | select.POLLNVAL) and not (mask & select.POLLIN):
            raise RuntimeError("RPMsg endpoint closed; remoteproc or RPMsg channel may have stopped")
        try:
            raw = os.read(self.endpoint_fd, 512)
        except BlockingIOError:
            return None
        if not raw:
            raise RuntimeError("RPMsg endpoint returned EOF")
        return raw

    def close(self) -> None:
        for name in ("endpoint_fd", "control_fd"):
            fd = getattr(self, name)
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
                setattr(self, name, None)


@dataclass(frozen=True)
class DwtClockMapping:
    m33_reference_us: int
    dwt_reference_cycles: int
    dwt_clock_hz: int
    linux_reference_wall_ns: int
    round_trip_ns: int
    linux_reference_mono_ns: int = 0


@dataclass(frozen=True)
class CsvAppendTimings:
    elapsed_timestamp_format_s: float
    ist_numpy_mapping_s: float
    ist_strftime_s: float
    adc_numeric_conversion_s: float
    csv_join_s: float
    csv_write_s: float
    durable_commit_s: float
    csv_bytes: int
    written: int

    @property
    def conversion_total_s(self) -> float:
        return (self.elapsed_timestamp_format_s + self.ist_numpy_mapping_s +
                self.ist_strftime_s + self.adc_numeric_conversion_s + self.csv_join_s)


@dataclass(frozen=True)
class BufferProcessingStats:
    sequence: int
    buffer_id: int
    record_count: int
    ddr_scan_crc_s: float
    record_validation_s: float
    conversion_s: float
    csv_write_s: float
    durable_commit_s: float
    release_s: float
    total_s: float
    csv_bytes: int


# ---------------------------------------------------------------------------
# Vectorised ASCII CSV formatting
# ---------------------------------------------------------------------------
_ASCII_0 = np.uint8(48)
_STRIP = np.uint8(0)


def _digit_matrix(values: np.ndarray, width: int, strip_leading: bool) -> np.ndarray:
    v = np.asarray(values, dtype=np.int64)
    if v.size and int(v.min()) < 0:
        raise ValueError("negative value passed to unsigned formatter")
    n = v.shape[0]
    out = np.empty((n, width), dtype=np.uint8)
    t = v.copy()
    for k in range(width - 1, -1, -1):
        out[:, k] = (t % 10).astype(np.uint8) + _ASCII_0
        t //= 10
    if t.size and np.any(t):
        raise OverflowError(f"value does not fit in {width} digits")
    if strip_leading:
        digits = np.ones(n, dtype=np.int64)
        t = v // 10
        while t.size and np.any(t):
            digits += (t > 0)
            t //= 10
        out[np.arange(width)[None, :] < (width - digits)[:, None]] = _STRIP
    return out


def _const_column(n: int, char: str) -> np.ndarray:
    return np.full((n, 1), ord(char), dtype=np.uint8)


def _fixed6_matrix(scaled: np.ndarray, whole_width: int = 13) -> np.ndarray:
    v = np.asarray(scaled, dtype=np.int64)
    whole = _digit_matrix(v // 1_000_000, whole_width, True)
    frac = _digit_matrix(v % 1_000_000, 6, False)
    return np.hstack((whole, _const_column(v.shape[0], "."), frac))


def _signed_fixed6_matrix(scaled: np.ndarray) -> np.ndarray:
    v = np.asarray(scaled, dtype=np.int64)
    sign = np.where(v < 0, np.uint8(ord("-")), _STRIP).astype(np.uint8)[:, None]
    return np.hstack((sign, _fixed6_matrix(np.abs(v), 6)))


def _ist_matrix(unix_ns: np.ndarray) -> np.ndarray:
    ist_us = np.asarray(unix_ns, dtype=np.int64) // 1000 + np.int64(19_800 * 1_000_000)
    seconds = ist_us // 1_000_000
    micro = ist_us % 1_000_000
    unique_seconds, inverse = np.unique(seconds, return_inverse=True)
    table = np.frombuffer(
        "".join(time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(int(sec)))
                for sec in unique_seconds).encode("ascii"),
        dtype=np.uint8).reshape(len(unique_seconds), 19)
    return np.hstack((table[inverse.reshape(-1)], _const_column(len(seconds), "."),
                      _digit_matrix(micro, 6, False)))


def _rows_to_text(fields: list) -> str:
    n = fields[0].shape[0]
    parts = []
    for i, field in enumerate(fields):
        if i:
            parts.append(_const_column(n, ","))
        parts.append(field)
    parts.append(_const_column(n, "\n"))
    matrix = np.hstack(parts)
    return matrix[matrix != _STRIP].tobytes().decode("ascii")


def _cycles_to_scaled(cycles: np.ndarray, dwt_hz: int, scale: int) -> np.ndarray:
    values = np.asarray(cycles, dtype=np.int64)
    g = math.gcd(int(scale), int(dwt_hz))
    num = int(scale) // g
    den = int(dwt_hz) // g
    if den == 1:
        return values * np.int64(num)
    d = np.int64(den)
    whole, rem = np.divmod(values, d)
    if num * den < 2 ** 62:
        return whole * np.int64(num) + (rem * np.int64(num) + d // 2) // d
    return np.array([(int(c) * num + den // 2) // den for c in values], dtype=np.int64)


def _dwt_to_unix_ns(cycles: np.ndarray, clock: DwtClockMapping) -> np.ndarray:
    values = np.asarray(cycles, dtype=np.int64)
    delta = values - np.int64(clock.dwt_reference_cycles)
    whole = np.floor_divide(delta, np.int64(clock.dwt_clock_hz))
    remainder = np.remainder(delta, np.int64(clock.dwt_clock_hz))
    delta_ns = whole * np.int64(1_000_000_000)
    delta_ns += (remainder * np.int64(1_000_000_000)) // np.int64(clock.dwt_clock_hz)
    return delta_ns + np.int64(clock.linux_reference_wall_ns)


class TripleCsvSessionWriter:
    """Manages 3 CSV files per triggered session inside <base>/<YYYY>/<MonthName>/<DD>/TrCount<N>/."""

    def __init__(self, output_dir: pathlib.Path, adc_filename: str,
                 p1_filename: str, p2_filename: str, chunk_rows: int,
                 input_range_volts: float = DEFAULT_ADC_INPUT_RANGE_MV / 1000.0,
                 selected_pairs: tuple[int, ...] = DEFAULT_SELECTED_PAIRS,
                 min_free_gb: float = DEFAULT_MIN_FREE_GB):
        self.output_dir = output_dir
        self.adc_filename = adc_filename
        self.p1_filename = p1_filename
        self.p2_filename = p2_filename
        self.session_dir: Optional[pathlib.Path] = None
        self.adc_path = output_dir / adc_filename
        self.p1_path = output_dir / p1_filename
        self.p2_path = output_dir / p2_filename
        self.chunk_rows = chunk_rows
        self.min_free_gb = float(min_free_gb)
        self.input_range_volts = float(input_range_volts)
        self.selected_pairs = tuple(int(p) for p in selected_pairs)
        self.channel_pairs = len(self.selected_pairs)
        self.active_channel_names = channel_names_for_selection(self.selected_pairs)
        self.active_slot_fields = slot_field_names_for_count(self.channel_pairs)
        self.adc_columns = combined_adc_columns_for_selection(self.selected_pairs)

        self.adc_file = None
        self.p1_file = None
        self.p2_file = None

        self.session_id: int = 0
        self.session_origin_cycles: Optional[int] = None
        self.previous_adc_start_cycles: Optional[int] = None
        self.adc_next_index = 1
        self.p1_next_index = 1
        self.p2_next_index = 1
        output_dir.mkdir(parents=True, exist_ok=True)

    def configure(self, input_range_volts: float, selected_pairs: tuple[int, ...]) -> None:
        self.input_range_volts = float(input_range_volts)
        self.selected_pairs = tuple(int(p) for p in selected_pairs)
        self.channel_pairs = len(self.selected_pairs)
        self.active_channel_names = channel_names_for_selection(self.selected_pairs)
        self.active_slot_fields = slot_field_names_for_count(self.channel_pairs)
        self.adc_columns = combined_adc_columns_for_selection(self.selected_pairs)

    def is_open(self) -> bool:
        return (self.adc_file is not None and not self.adc_file.closed and
                self.p1_file is not None and not self.p1_file.closed and
                self.p2_file is not None and not self.p2_file.closed)

    def ensure_storage(self) -> float:
        return ensure_storage_available(
            self.output_dir,
            self.min_free_gb,
            exclude_dir=self.session_dir if self.is_open() else None,
        )

    def start_new_session(self, session_id: int, origin_cycles: int,
                          now: Optional[dt.datetime] = None) -> None:
        if self.is_open():
            self.close(f"switching to session {session_id}")

        self.ensure_storage()
        self.session_dir = allocate_next_train_folder(self.output_dir, now=now)
        self.adc_path = self.session_dir / self.adc_filename
        self.p1_path = self.session_dir / self.p1_filename
        self.p2_path = self.session_dir / self.p2_filename

        self.session_id = session_id
        self.session_origin_cycles = int(origin_cycles)
        self.previous_adc_start_cycles = None
        self.adc_next_index = 1
        self.p1_next_index = 1
        self.p2_next_index = 1

        self.adc_file = self.adc_path.open("w", encoding="utf-8", newline="", buffering=1024 * 1024)
        self.p1_file = self.p1_path.open("w", encoding="utf-8", newline="", buffering=64 * 1024)
        self.p2_file = self.p2_path.open("w", encoding="utf-8", newline="", buffering=64 * 1024)

        self.adc_file.write(",".join(self.adc_columns) + "\n")
        self.p1_file.write(",".join(PULSE_COLUMNS) + "\n")
        self.p2_file.write(",".join(PULSE_COLUMNS) + "\n")
        self.flush()
        LOG.info("Session %d folder created: %s (%s [%d ch], %s, %s)",
                 session_id, self.session_dir, self.adc_path.name,
                 len(self.active_channel_names), self.p1_path.name, self.p2_path.name)

    def append_adc_records(self, records: np.ndarray, clock: DwtClockMapping) -> CsvAppendTimings:
        if not self.is_open():
            raise RuntimeError("Session CSV files are not open")
        count = len(records)
        if count <= 0:
            return CsvAppendTimings(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0)

        starts = records["start_timestamp"].view(np.int64)
        ends = records["end_timestamp"].view(np.int64)
        if np.any(ends < starts):
            bad = int(np.flatnonzero(ends < starts)[0])
            raise ProtocolError(f"Record {bad} has end timestamp before start")
        if count > 1 and np.any(starts[1:] <= starts[:-1]):
            bad = int(np.flatnonzero(starts[1:] <= starts[:-1])[0]) + 1
            raise ProtocolError(f"DWT start timestamps are not increasing at record {bad}")

        origin = int(self.session_origin_cycles) if self.session_origin_cycles is not None else int(starts[0])
        if int(starts[0]) < origin:
            origin = int(starts[0])
            self.session_origin_cycles = origin
        previous = self.previous_adc_start_cycles
        if previous is not None and int(starts[0]) <= int(previous):
            raise ProtocolError("DWT timestamps are not increasing across shared-DDR buffers")

        dt_cycles = np.empty(count, dtype=np.int64)
        dt_cycles[0] = 0 if previous is None else int(starts[0]) - int(previous)
        if count > 1:
            dt_cycles[1:] = starts[1:] - starts[:-1]

        self.adc_file.seek(0, os.SEEK_END)
        adc_pos = self.adc_file.tell()
        first_written = self.adc_next_index
        written = 0
        elapsed_fmt_s = 0.0
        ist_map_s = 0.0
        ist_str_s = 0.0
        adc_num_s = 0.0
        csv_join_s = 0.0
        csv_write_s = 0.0
        scale = self.input_range_volts * 1_000_000.0 / 32768.0

        try:
            for begin in range(0, count, self.chunk_rows):
                end = min(begin + self.chunk_rows, count)
                sl = slice(begin, end)
                n = end - begin

                t0 = time.perf_counter()
                row_index = _digit_matrix(
                    np.arange(first_written + begin, first_written + end, dtype=np.int64), 19, True)
                elapsed_start = _fixed6_matrix(
                    _cycles_to_scaled(starts[sl] - np.int64(origin), clock.dwt_clock_hz, 1_000_000))
                elapsed_end = _fixed6_matrix(
                    _cycles_to_scaled(ends[sl] - np.int64(origin), clock.dwt_clock_hz, 1_000_000))
                difference = _fixed6_matrix(
                    _cycles_to_scaled(ends[sl] - starts[sl], clock.dwt_clock_hz, 1_000_000))
                elapsed_fmt_s += time.perf_counter() - t0

                t0 = time.perf_counter()
                start_ns = _dwt_to_unix_ns(starts[sl], clock)
                end_ns = _dwt_to_unix_ns(ends[sl], clock)
                ist_map_s += time.perf_counter() - t0

                t0 = time.perf_counter()
                ist_start = _ist_matrix(start_ns)
                ist_end = _ist_matrix(end_ns)
                ist_str_s += time.perf_counter() - t0

                t0 = time.perf_counter()
                delta_seconds = _fixed6_matrix(
                    _cycles_to_scaled(dt_cycles[sl], clock.dwt_clock_hz, 1_000_000))
                channel_text = [
                    _signed_fixed6_matrix(
                        np.rint(records[slot_field][sl].astype(np.float64) * scale).astype(np.int64))
                    for slot_field in self.active_slot_fields
                ]
                adc_num_s += time.perf_counter() - t0

                t0 = time.perf_counter()
                combined_text = _rows_to_text(
                    [row_index, elapsed_start, elapsed_end, difference,
                     ist_start, ist_end, elapsed_start, delta_seconds] + channel_text)
                csv_join_s += time.perf_counter() - t0

                t0 = time.perf_counter()
                self.adc_file.write(combined_text)
                csv_write_s += time.perf_counter() - t0
                del combined_text, channel_text, delta_seconds, ist_start, ist_end, elapsed_end, difference
                written += n

            t0 = time.perf_counter()
            self.adc_file.flush()
            os.fsync(self.adc_file.fileno())
            commit_s = time.perf_counter() - t0
        except Exception:
            try:
                self.adc_file.seek(adc_pos)
                self.adc_file.truncate(adc_pos)
                self.adc_file.flush()
                os.fsync(self.adc_file.fileno())
            except OSError:
                pass
            raise

        self.previous_adc_start_cycles = int(starts[-1])
        self.adc_next_index += written
        bytes_written = self.adc_file.tell() - adc_pos
        return CsvAppendTimings(
            elapsed_timestamp_format_s=elapsed_fmt_s,
            ist_numpy_mapping_s=ist_map_s,
            ist_strftime_s=ist_str_s,
            adc_numeric_conversion_s=adc_num_s,
            csv_join_s=csv_join_s,
            csv_write_s=csv_write_s,
            durable_commit_s=commit_s,
            csv_bytes=bytes_written,
            written=written,
        )

    def append_pulses(self, pulses: list[tuple[int, int, int]],
                      clock: DwtClockMapping) -> tuple[int, int, float, float]:
        if not self.is_open() or not pulses:
            return 0, 0, 0.0, 0.0
        origin = int(self.session_origin_cycles or 0)
        p1_rows = [(s, e) for pin_id, s, e in pulses if pin_id == 1]
        p2_rows = [(s, e) for pin_id, s, e in pulses if pin_id == 2]
        process_s = 0.0
        write_s = 0.0

        for rows, handle, is_p1 in ((p1_rows, self.p1_file, True), (p2_rows, self.p2_file, False)):
            if not rows:
                continue
            t0 = time.perf_counter()
            starts = np.array([max(origin, r[0]) for r in rows], dtype=np.int64)
            ends = np.array([max(r[0], r[1]) for r in rows], dtype=np.int64)
            n = len(rows)
            first_idx = self.p1_next_index if is_p1 else self.p2_next_index
            row_index = _digit_matrix(np.arange(first_idx, first_idx + n, dtype=np.int64), 19, True)
            elapsed_start = _fixed6_matrix(
                _cycles_to_scaled(starts - np.int64(origin), clock.dwt_clock_hz, 1_000_000))
            elapsed_end = _fixed6_matrix(
                _cycles_to_scaled(ends - np.int64(origin), clock.dwt_clock_hz, 1_000_000))
            difference = _fixed6_matrix(
                _cycles_to_scaled(ends - starts, clock.dwt_clock_hz, 1_000_000))
            ist_start = _ist_matrix(_dwt_to_unix_ns(starts, clock))
            ist_end = _ist_matrix(_dwt_to_unix_ns(ends, clock))
            text = _rows_to_text([row_index, elapsed_start, elapsed_end, difference, ist_start, ist_end])
            process_s += time.perf_counter() - t0

            t0 = time.perf_counter()
            handle.write(text)
            write_s += time.perf_counter() - t0
            if is_p1:
                self.p1_next_index += n
            else:
                self.p2_next_index += n
        return len(p1_rows), len(p2_rows), process_s, write_s

    def flush(self) -> None:
        for handle in (self.adc_file, self.p1_file, self.p2_file):
            if handle is not None and not handle.closed:
                handle.flush()
                os.fsync(handle.fileno())

    def close(self, reason: str = "") -> None:
        for handle in (self.adc_file, self.p1_file, self.p2_file):
            if handle is not None and not handle.closed:
                try:
                    handle.flush()
                    os.fsync(handle.fileno())
                finally:
                    handle.close()
        self.adc_file = None
        self.p1_file = None
        self.p2_file = None
        if reason:
            LOG.info("Session %d CSV files closed (%s)", self.session_id, reason)



# ---------------------------------------------------------------------------
# Onboard RGB LED status indicator via Linux PWM sysfs (Red + Green + Blue)
#   Active-HIGH: duty_cycle = 1000000 (ON), duty_cycle = 0 (OFF)
#   Red   = /sys/class/pwm/pwmchip4/pwm2 -> STARTING / ERROR
#   Green = /sys/class/pwm/pwmchip0/pwm0 -> ARMED (ready for P1/P2)
#   Blue  = /sys/class/pwm/pwmchip0/pwm2 -> CAPTURING (blinking)
# ---------------------------------------------------------------------------
DEFAULT_PWM_GB_CHIP = "/sys/class/pwm/pwmchip0"
DEFAULT_PWM_R_CHIP = "/sys/class/pwm/pwmchip4"
PWM_CHANNEL_GREEN = 0
PWM_CHANNEL_BLUE = 2
PWM_CHANNEL_RED = 2
PWM_PERIOD_NS = 1_000_000
PWM_CAPTURE_BLINK_INTERVAL_S = 0.25  # 2 Hz blink (250 ms ON / 250 ms OFF)


class PwmStatusLed:
    """Drives the FRDM-i.MX93 onboard RGB PWM LED (Red, Green, blinking Blue)."""

    def __init__(self, gb_chip_path: str = DEFAULT_PWM_GB_CHIP,
                 red_chip_path: str = DEFAULT_PWM_R_CHIP,
                 red_channel: int = PWM_CHANNEL_RED,
                 green_channel: int = PWM_CHANNEL_GREEN,
                 blue_channel: int = PWM_CHANNEL_BLUE,
                 period_ns: int = PWM_PERIOD_NS,
                 blink_interval_s: float = PWM_CAPTURE_BLINK_INTERVAL_S,
                 active_low: bool = False,
                 enabled: bool = True):
        self.gb_chip_path = pathlib.Path(gb_chip_path)
        self.red_chip_path = pathlib.Path(red_chip_path)
        self.red_channel = int(red_channel)
        self.green_channel = int(green_channel)
        self.blue_channel = int(blue_channel)
        self.period_ns = int(period_ns)
        self.blink_interval_s = max(0.05, float(blink_interval_s))
        self.active_low = bool(active_low)
        self.enabled = bool(enabled)
        self._ready = False
        self._red_ready = False
        self._lock = threading.Lock()
        self._blink_stop = threading.Event()
        self._blink_thread: Optional[threading.Thread] = None

    @staticmethod
    def _write_sysfs(path: pathlib.Path, value: str) -> None:
        path.write_text(value + "\n", encoding="ascii")

    def _init_channel(self, chip_path: pathlib.Path, channel: int) -> None:
        pwm_dir = chip_path / f"pwm{channel}"
        if not pwm_dir.is_dir():
            try:
                self._write_sysfs(chip_path / "export", str(channel))
            except OSError:
                if not pwm_dir.is_dir():
                    raise
            deadline = time.monotonic() + 0.5
            while not (pwm_dir / "period").exists() and time.monotonic() < deadline:
                time.sleep(0.01)
        try:
            self._write_sysfs(pwm_dir / "duty_cycle", "0")
        except OSError:
            pass
        self._write_sysfs(pwm_dir / "period", str(self.period_ns))
        off_duty = str(self.period_ns if self.active_low else 0)
        self._write_sysfs(pwm_dir / "duty_cycle", off_duty)
        self._write_sysfs(pwm_dir / "enable", "1")

    def open(self) -> None:
        if not self.enabled:
            return
        if not self.gb_chip_path.is_dir():
            LOG.warning("Status LED disabled: %s not found", self.gb_chip_path)
            return
        try:
            self._init_channel(self.gb_chip_path, self.green_channel)
            self._init_channel(self.gb_chip_path, self.blue_channel)
            self._ready = True
        except OSError as exc:
            self._ready = False
            LOG.warning("Status LED (G/B) initialization skipped (%s); continuing without LED", exc)
            return

        if self.red_chip_path.is_dir():
            try:
                self._init_channel(self.red_chip_path, self.red_channel)
                self._red_ready = True
            except OSError as exc:
                self._red_ready = False
                LOG.warning("Red LED initialization skipped (%s); continuing with Green/Blue only", exc)

        self.set_error()  # Red ON during startup/handshake until ARMED
        LOG.info("Status LED ready (Red=%s/pwm%d [INIT/ERR], Green=%s/pwm%d [ARMED], Blue=%s/pwm%d [CAPTURING blink])",
                 self.red_chip_path, self.red_channel,
                 self.gb_chip_path, self.green_channel,
                 self.gb_chip_path, self.blue_channel)

    def _stop_blink(self) -> None:
        self._blink_stop.set()
        thread = self._blink_thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=self.blink_interval_s * 2.0 + 0.2)
        self._blink_thread = None

    def _set_raw(self, red_on: bool, green_on: bool, blue_on: bool) -> None:
        with self._lock:
            if not self._ready:
                return
            try:
                on_val = 0 if self.active_low else self.period_ns
                off_val = self.period_ns if self.active_low else 0
                g_duty = str(on_val if green_on else off_val)
                b_duty = str(on_val if blue_on else off_val)
                self._write_sysfs(self.gb_chip_path / f"pwm{self.green_channel}" / "duty_cycle", g_duty)
                self._write_sysfs(self.gb_chip_path / f"pwm{self.blue_channel}" / "duty_cycle", b_duty)
                if self._red_ready:
                    r_duty = str(on_val if red_on else off_val)
                    self._write_sysfs(self.red_chip_path / f"pwm{self.red_channel}" / "duty_cycle", r_duty)
            except OSError as exc:
                LOG.warning("Status LED update failed (%s); disabling LED updates", exc)
                self._ready = False

    def _blink_blue_worker(self) -> None:
        blue_on = True
        while not self._blink_stop.is_set() and self._ready:
            self._set_raw(False, False, blue_on)
            blue_on = not blue_on
            if self._blink_stop.wait(self.blink_interval_s):
                break

    def set_off(self) -> None:
        self._stop_blink()
        self._set_raw(False, False, False)

    def set_error(self) -> None:
        self._stop_blink()
        self._set_raw(True, False, False)

    def set_armed(self) -> None:
        self._stop_blink()
        self._set_raw(False, True, False)

    def set_capturing(self) -> None:
        if not self._ready:
            return
        if self._blink_thread is not None and self._blink_thread.is_alive():
            return
        self._blink_stop.clear()
        self._set_raw(False, False, True)
        self._blink_thread = threading.Thread(
            target=self._blink_blue_worker,
            name="pwm-blue-blink",
            daemon=True,
        )
        self._blink_thread.start()

    def close(self, keep_error: bool = False) -> None:
        self._stop_blink()
        if keep_error:
            self.set_error()
        else:
            self.set_off()


class SharedDdrReceiver:
    def __init__(self, transport: RpmsgCharTransport, writer: TripleCsvSessionWriter,
                 phys_base: int, endpoint_timeout: float, time_sync_timeout: float,
                 stop_timeout: float, min_free_mib: int,
                 release_after_copy: bool = False,
                 runtime_config: Optional[RuntimeConfig] = None,
                 send_config: bool = True, config_timeout: float = 10.0,
                 status_led: Optional[PwmStatusLed] = None):
        self.transport = transport
        self.writer = writer
        self.phys_base = phys_base
        self.endpoint_timeout = endpoint_timeout
        self.time_sync_timeout = time_sync_timeout
        self.stop_timeout = stop_timeout
        self.min_free_mib = min_free_mib
        self.release_after_copy = release_after_copy
        self.runtime_config = runtime_config or RuntimeConfig()
        self.send_config = send_config
        self.config_timeout = config_timeout
        self.active_config = self.runtime_config
        self.status_led = status_led or PwmStatusLed(enabled=False)
        self.memory: Optional[mmap.mmap] = None
        self.mem_fd: Optional[int] = None
        self.mapping: Optional[DwtClockMapping] = None
        self.stop_requested = False
        self.stop_sent = False
        self.stop_ack_received = False
        self.stop_last_sent = 0.0
        self.stop_started_at: Optional[float] = None
        self.last_sequence: Optional[int] = None
        self.active_session_id: Optional[int] = None
        self.sessions_completed = 0
        self._reset_session_counters()

    def _reset_session_counters(self) -> None:
        self.session_records_written = 0
        self.session_buffers = 0
        self.session_p1_pulses = 0
        self.session_p2_pulses = 0
        self.session_csv_bytes = 0
        self.session_pulse_process_s = 0.0
        self.session_pulse_write_s = 0.0
        self.session_wall_start: Optional[float] = None
        self.session_buffer_stats: list[BufferProcessingStats] = []

    def _apply_runtime_config(self) -> None:
        if not self.send_config:
            self.writer.configure(self.active_config.input_range_volts,
                                  self.active_config.selected_pairs)
            LOG.info("CONFIG_SET skipped (--no-config); assuming M33 defaults: %s",
                     self.active_config.summary())
            return

        self.runtime_config.validate()
        self.transport.send(config_set_packet(self.runtime_config))
        LOG.info("CONFIG_SET sent: %s", self.runtime_config.summary())
        deadline = time.monotonic() + self.config_timeout
        while time.monotonic() < deadline:
            raw = self.transport.receive(deadline - time.monotonic())
            if raw is None:
                continue
            fields = parse_header(raw)
            if fields[1] != MSG_CONFIG_ACK:
                raise ProtocolError(f"Unexpected RPMsg message {fields[1]} while awaiting CONFIG_ACK")
            status_code, effective_cfg = parse_config_ack(raw)
            status_name = CFG_STATUS_NAMES.get(status_code, f"ERR_UNKNOWN({status_code})")
            if status_code != 0:
                raise RuntimeError(
                    f"M33 rejected CONFIG_SET with status {status_code} ({status_name}); "
                    f"active M33 config remains: {effective_cfg.summary()}"
                )
            self.active_config = effective_cfg
            self.writer.configure(effective_cfg.input_range_volts, effective_cfg.selected_pairs)
            LOG.info("CONFIG_ACK OK: %s", effective_cfg.summary())
            return
        raise TimeoutError(f"No CONFIG_ACK within {self.config_timeout:.1f}s")

    def _time_sync(self) -> None:
        self.transport.send(control_packet(MSG_HELLO))
        LOG.info("HELLO sent")
        self._apply_runtime_config()
        t1_mono = time.monotonic_ns()
        t1_wall = time.time_ns()
        self.transport.send(control_packet(MSG_TIME_SYNC_REQ))
        LOG.info("TIME_SYNC_REQ sent")
        deadline = time.monotonic() + self.time_sync_timeout
        while time.monotonic() < deadline:
            raw = self.transport.receive(deadline - time.monotonic())
            if raw is None:
                continue
            fields = parse_header(raw)
            if fields[1] != MSG_TIME_SYNC_RESP:
                raise ProtocolError(f"Unexpected RPMsg message {fields[1]} during time sync")
            t2_mono = time.monotonic_ns()
            m33_us, dwt_cycles, dwt_hz = parse_time_sync(raw)
            rtt_ns = max(0, t2_mono - t1_mono)
            wall_mid_ns = t1_wall + rtt_ns // 2
            mono_mid_ns = t1_mono + rtt_ns // 2
            self.mapping = DwtClockMapping(m33_us, dwt_cycles, dwt_hz, wall_mid_ns, rtt_ns, mono_mid_ns)
            ist = dt.datetime.fromtimestamp(wall_mid_ns / 1_000_000_000,
                                             tz=dt.timezone.utc).astimezone(IST_TZ)
            LOG.info("TIME_SYNC complete: M33_us=%d DWT_cycles=%d DWT_Hz=%d RTT=%.3f ms IST_anchor=%s",
                     m33_us, dwt_cycles, dwt_hz, rtt_ns / 1e6,
                     ist.isoformat(timespec="microseconds"))
            return
        raise TimeoutError(f"No TIME_SYNC_RESP within {self.time_sync_timeout:.1f}s")


    def _sync_wall_clock_if_stepped(self, now_wall_ns: Optional[int] = None,
                                    now_mono_ns: Optional[int] = None,
                                    threshold_ns: int = 500_000_000) -> bool:
        """Detect NTP or manual Linux wall-clock steps and shift the DWT->IST anchor automatically."""
        if self.mapping is None or self.mapping.linux_reference_mono_ns == 0:
            return False
        cur_mono = time.monotonic_ns() if now_mono_ns is None else int(now_mono_ns)
        cur_wall = time.time_ns() if now_wall_ns is None else int(now_wall_ns)
        expected_wall = self.mapping.linux_reference_wall_ns + (cur_mono - self.mapping.linux_reference_mono_ns)
        step_ns = cur_wall - expected_wall
        if abs(step_ns) < threshold_ns:
            return False
        new_ref_wall_ns = self.mapping.linux_reference_wall_ns + step_ns
        self.mapping = DwtClockMapping(
            m33_reference_us=self.mapping.m33_reference_us,
            dwt_reference_cycles=self.mapping.dwt_reference_cycles,
            dwt_clock_hz=self.mapping.dwt_clock_hz,
            linux_reference_wall_ns=new_ref_wall_ns,
            round_trip_ns=self.mapping.round_trip_ns,
            linux_reference_mono_ns=self.mapping.linux_reference_mono_ns,
        )
        ist_now = dt.datetime.fromtimestamp(cur_wall / 1_000_000_000,
                                            tz=dt.timezone.utc).astimezone(IST_TZ)
        LOG.warning("Linux wall clock stepped by %+.3f s (NTP/RTC update); re-anchored IST mapping (now=%s)",
                    step_ns / 1e9, ist_now.isoformat(timespec="microseconds"))
        return True

    def _anchor_session_clock(self, session_start_cycles: int,
                              now_wall_ns: Optional[int] = None,
                              now_mono_ns: Optional[int] = None) -> dt.datetime:
        """Freshly anchor DWT->IST mapping to the current Linux wall clock for each new session.

        Eliminates both stale startup TIME_SYNC anchors (late NTP syncs) and
        long-term M33 DWT vs Linux oscillator drift across multi-day uptime,
        while preserving exact DWT sub-microsecond timing within the session.
        """
        cur_wall = time.time_ns() if now_wall_ns is None else int(now_wall_ns)
        cur_mono = time.monotonic_ns() if now_mono_ns is None else int(now_mono_ns)
        if self.mapping is not None:
            self.mapping = DwtClockMapping(
                m33_reference_us=self.mapping.m33_reference_us,
                dwt_reference_cycles=int(session_start_cycles),
                dwt_clock_hz=self.mapping.dwt_clock_hz,
                linux_reference_wall_ns=cur_wall,
                round_trip_ns=self.mapping.round_trip_ns,
                linux_reference_mono_ns=cur_mono,
            )
        return dt.datetime.fromtimestamp(cur_wall / 1_000_000_000,
                                         tz=dt.timezone.utc).astimezone(IST_TZ)

    def _map_shared_ddr(self) -> None:
        if os.geteuid() != 0:
            raise PermissionError("Run as root: /dev/mem access is required")
        if self.phys_base % mmap.PAGESIZE:
            raise ValueError("Shared DDR physical base must be page aligned")
        if self.phys_base < 0xC0000000 or self.phys_base + REGION_SIZE > 0xD0000000:
            raise ValueError("Shared DDR mapping must remain inside A55 carveout 0xC0000000..0xCFFFFFFF")
        self.mem_fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC | os.O_CLOEXEC)
        page_base = self.phys_base & ~(mmap.PAGESIZE - 1)
        delta = self.phys_base - page_base
        self.memory = mmap.mmap(self.mem_fd, delta + REGION_SIZE,
                                flags=mmap.MAP_SHARED,
                                prot=mmap.PROT_READ | mmap.PROT_WRITE,
                                offset=page_base)
        LOG.info("Mapped shared DDR: A55=0x%08X M33=0x%08X region=%u bytes (%.2f MiB)",
                 self.phys_base, self.phys_base + 0x10000000,
                 REGION_SIZE, REGION_SIZE / (1024 ** 2))

    def _verify_buffer(self, sequence: int, buffer_id: int, count: int) -> tuple[np.ndarray, int, float, float]:
        assert self.memory is not None
        if not (0 <= buffer_id < BUFFER_COUNT):
            raise ProtocolError(f"BUFFER_READY buffer_id={buffer_id} is invalid")
        max_records = self.active_config.records_per_buffer
        if not (1 <= count <= max_records):
            raise ProtocolError(f"BUFFER_READY record_count={count} exceeds configured limit {max_records}")
        control_offset = buffer_id * DESCRIPTOR_SIZE
        fields = CONTROL.unpack_from(self.memory, control_offset)
        magic, version, state, desc_seq, desc_count, record_size, expected_crc, _reserved = fields
        if (magic, version) != (CONTROL_MAGIC, CONTROL_VERSION) or _reserved != 0:
            raise ProtocolError(f"Buffer {buffer_id}: invalid descriptor header")
        if state not in (STATE_READY, STATE_READING):
            raise ProtocolError(f"Buffer {buffer_id}: unexpected descriptor state={state}")
        if desc_seq != sequence or desc_count != count or record_size != RECORD_SIZE:
            raise ProtocolError(f"Buffer {buffer_id}: descriptor mismatch")

        struct.pack_into("<I", self.memory, control_offset + 8, STATE_READING)
        data_start = DATA_OFFSET + buffer_id * BUFFER_SIZE

        t0 = time.perf_counter()
        ddr_view = np.frombuffer(self.memory, dtype=RECORD_DTYPE, count=count, offset=data_start)
        records = np.empty(count, dtype=RECORD_DTYPE)
        for name in RECORD_DTYPE.names:
            records[name] = ddr_view[name]
        del ddr_view
        actual_crc = zlib.crc32(records.tobytes()) & 0xFFFFFFFF
        ddr_scan_crc_s = time.perf_counter() - t0
        if actual_crc != expected_crc:
            raise ProtocolError(
                f"Buffer {buffer_id} seq={sequence}: CRC mismatch Linux=0x{actual_crc:08X}, M33=0x{expected_crc:08X}"
            )

        t0 = time.perf_counter()
        starts = records["start_timestamp"].view(np.int64)
        ends = records["end_timestamp"].view(np.int64)
        if np.any(ends < starts):
            raise ProtocolError(f"Buffer {buffer_id} seq={sequence}: end < start")
        if count > 1 and np.any(starts[1:] <= starts[:-1]):
            raise ProtocolError(f"Buffer {buffer_id} seq={sequence}: non-increasing start timestamp")
        validation_s = time.perf_counter() - t0
        return records, actual_crc, ddr_scan_crc_s, validation_s

    def _release_buffer(self, sequence: int, buffer_id: int) -> None:
        assert self.memory is not None
        struct.pack_into("<I", self.memory, buffer_id * DESCRIPTOR_SIZE + 8, STATE_FREE)
        self.transport.send(control_packet(MSG_BUFFER_RELEASE, sequence, buffer_id, BUFFER_COUNT))

    def _handle_session_start(self, raw: bytes) -> None:
        session_id, start_cycles = parse_session_start(raw)
        session_ist = self._anchor_session_clock(start_cycles)
        self.active_session_id = session_id
        self._reset_session_counters()
        self.session_wall_start = time.perf_counter()
        self.writer.start_new_session(session_id, start_cycles, now=session_ist)
        self.status_led.set_capturing()
        LOG.info("SESSION %d STARTED (trigger DWT=%d, IST=%s); capturing AD7616 + P1/P2 pulses...",
                 session_id, start_cycles, session_ist.isoformat(timespec="microseconds"))

    def _handle_pulse_data(self, raw: bytes) -> None:
        if self.mapping is None:
            raise RuntimeError("Received PULSE_DATA before TIME_SYNC")
        session_id, pulses = parse_pulse_data(raw)
        if not self.writer.is_open():
            session_ist = self._anchor_session_clock(pulses[0][1])
            self._reset_session_counters()
            self.session_wall_start = time.perf_counter()
            self.writer.start_new_session(session_id, pulses[0][1], now=session_ist)
            self.status_led.set_capturing()
            self.active_session_id = session_id
        p1_n, p2_n, proc_s, write_s = self.writer.append_pulses(pulses, self.mapping)
        self.session_p1_pulses += p1_n
        self.session_p2_pulses += p2_n
        self.session_pulse_process_s += proc_s
        self.session_pulse_write_s += write_s

    def _handle_buffer_ready(self, fields: tuple[int, ...]) -> None:
        buffer_started = time.perf_counter()
        _magic, msg_type, sequence, buffer_id, total_buffers, count, payload_len, flags, crc = fields
        if (total_buffers != BUFFER_COUNT or payload_len != 0 or flags != 0 or crc != 0 or sequence == 0):
            raise ProtocolError("BUFFER_READY notification fields are invalid")
        if self.last_sequence is not None and sequence != self.last_sequence + 1:
            raise ProtocolError(f"Out-of-order BUFFER_READY sequence {sequence}; expected {self.last_sequence + 1}")
        if self.mapping is None:
            raise RuntimeError("Cannot process shared DDR before DWT time synchronization")

        needed_bytes = count * CSV_BYTES_PER_RECORD_ESTIMATE + self.min_free_mib * 1024 * 1024
        free_bytes = shutil.disk_usage(self.writer.output_dir).free
        if free_bytes < needed_bytes or (free_bytes / (1024 ** 3)) < self.writer.min_free_gb:
            self.writer.ensure_storage()
            free_bytes = shutil.disk_usage(self.writer.output_dir).free
        if free_bytes < needed_bytes:
            raise RuntimeError(
                f"Insufficient free storage for CSV commit ({free_bytes / (1024 ** 2):.1f} MiB free)"
            )

        records, _crc, ddr_scan_crc_s, validation_s = self._verify_buffer(sequence, buffer_id, count)

        release_s = 0.0
        if self.release_after_copy:
            t0 = time.perf_counter()
            self._release_buffer(sequence, buffer_id)
            release_s = time.perf_counter() - t0

        timing = self.writer.append_adc_records(records, self.mapping)
        del records

        if not self.release_after_copy:
            t0 = time.perf_counter()
            self._release_buffer(sequence, buffer_id)
            release_s = time.perf_counter() - t0

        total_s = time.perf_counter() - buffer_started
        self.session_records_written += timing.written
        self.session_csv_bytes += timing.csv_bytes
        self.session_buffer_stats.append(BufferProcessingStats(
            sequence=sequence,
            buffer_id=buffer_id,
            record_count=count,
            ddr_scan_crc_s=ddr_scan_crc_s,
            record_validation_s=validation_s,
            conversion_s=timing.conversion_total_s,
            csv_write_s=timing.csv_write_s,
            durable_commit_s=timing.durable_commit_s,
            release_s=release_s,
            total_s=total_s,
            csv_bytes=timing.csv_bytes,
        ))
        self.last_sequence = sequence
        self.session_buffers += 1
        LOG.info("Session %s buffer seq=%d (id=%d): records=%s (read=%.3fs proc=%.3fs write=%.3fs total=%.3fs)",
                 self.active_session_id, sequence, buffer_id, f"{count:,}",
                 ddr_scan_crc_s, validation_s + timing.conversion_total_s,
                 timing.csv_write_s + timing.durable_commit_s, total_s)

    def _handle_session_end(self, fields: tuple[int, ...]) -> None:
        session_id = fields[2]
        t_close0 = time.perf_counter()
        self.writer.close(f"session {session_id} inactivity end")
        close_s = time.perf_counter() - t_close0

        wall_elapsed_s = (time.perf_counter() - self.session_wall_start) if self.session_wall_start is not None else 0.0
        self.sessions_completed += 1

        read_s = sum(b.ddr_scan_crc_s for b in self.session_buffer_stats)
        process_s = (sum(b.record_validation_s + b.conversion_s for b in self.session_buffer_stats)
                     + self.session_pulse_process_s)
        write_s = (sum(b.csv_write_s + b.durable_commit_s for b in self.session_buffer_stats)
                   + self.session_pulse_write_s + close_s)
        active_total_s = read_s + process_s + write_s
        agg_rate = (self.session_records_written / active_total_s) if active_total_s > 0 else 0.0

        LOG.info("======================================================================")
        LOG.info("SESSION %d COMPLETE | ADC written=%s | buffers=%d (%.0f rec/s) | P1=%d | P2=%d",
                 session_id, f"{self.session_records_written:,}",
                 self.session_buffers, agg_rate,
                 self.session_p1_pulses, self.session_p2_pulses)
        LOG.info("  Elapsed (read/proc/write): read=%.6f s | process=%.6f s | write=%.6f s | total=%.6f s",
                 read_s, process_s, write_s, active_total_s)
        LOG.info("  Session wall elapsed     : %.6f s (SESSION_START -> CSV closed)", wall_elapsed_s)
        LOG.info("  Session Folder           : %s", self.writer.session_dir)
        LOG.info("  Combined ADC CSV         : %s", self.writer.adc_path)
        LOG.info("  P1 Pulse CSV             : %s", self.writer.p1_path)
        LOG.info("  P2 Pulse CSV             : %s", self.writer.p2_path)
        LOG.info("======================================================================")
        self.active_session_id = None
        if not self.stop_requested:
            self.status_led.set_armed()
            LOG.info("ARMED: waiting for next falling edge on P1 (GPIO_IO21) or P2 (GPIO_IO20)")
        else:
            self.status_led.set_off()

    def request_stop(self) -> None:
        self.stop_requested = True
        if self.stop_started_at is None:
            self.stop_started_at = time.monotonic()

    def _service_stop(self) -> None:
        if not self.stop_requested or self.stop_ack_received:
            return
        if self.stop_started_at is None:
            self.stop_started_at = time.monotonic()
        if time.monotonic() - self.stop_started_at > self.stop_timeout:
            raise TimeoutError(f"M33 did not complete STOP drain within {self.stop_timeout:.1f}s")
        if not self.stop_sent or time.monotonic() - self.stop_last_sent >= 1.0:
            self.transport.send(control_packet(MSG_STOP))
            self.stop_sent = True
            self.stop_last_sent = time.monotonic()
            LOG.info("STOP sent; waiting for M33 to drain and send STOP_ACK")

    def run(self) -> int:
        self.status_led.open()
        endpoint = self.transport.open()
        LOG.info("RPMsg endpoint ready: %s local=%d remote=%d",
                 endpoint, LINUX_ENDPOINT_ADDRESS, M33_ENDPOINT_ADDRESS)
        self._map_shared_ddr()
        self._time_sync()
        free_gb = self.writer.ensure_storage()
        LOG.info("Base folder: %s | Storage free: %.2f GiB (min %.2f GiB) | Active config: %s",
                 self.writer.output_dir, free_gb, self.writer.min_free_gb,
                 self.active_config.summary())
        self.status_led.set_armed()
        LOG.info("ARMED: waiting for falling edge on P1 (GPIO_IO21) or P2 (GPIO_IO20); Ctrl+C to exit")

        while not self.stop_ack_received:
            self._service_stop()
            timeout = 0.25 if self.stop_requested else 0.5
            if sys.stdin.isatty():
                try:
                    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                    if ready and sys.stdin.readline().strip().lower() in ("s", "stop"):
                        self.request_stop()
                except (OSError, ValueError):
                    pass
            raw = self.transport.receive(timeout)
            if raw is None:
                if self.active_session_id is None:
                    self._sync_wall_clock_if_stepped()
                continue
            fields = parse_header(raw)
            msg_type = fields[1]
            if msg_type == MSG_SESSION_START:
                self._handle_session_start(raw)
            elif msg_type == MSG_PULSE_DATA:
                self._handle_pulse_data(raw)
            elif msg_type == MSG_BUFFER_READY:
                self._handle_buffer_ready(fields)
            elif msg_type == MSG_SESSION_END:
                self._handle_session_end(fields)
            elif msg_type == MSG_STOP_ACK:
                self.stop_ack_received = True
                LOG.info("STOP_ACK received; sessions completed=%d", self.sessions_completed)
            elif msg_type == MSG_TIME_SYNC_RESP:
                parse_time_sync(raw)
            else:
                raise ProtocolError(f"Unexpected RPMsg message type {msg_type}")
        return 0

    def close(self, keep_error_led: bool = False) -> None:
        self.status_led.close(keep_error=keep_error_led)
        if self.memory is not None:
            self.memory.close()
            self.memory = None
        if self.mem_fd is not None:
            os.close(self.mem_fd)
            self.mem_fd = None


@dataclass(frozen=True)
class AppSettings:
    ctrl: str = DEFAULT_CTRL
    endpoint: Optional[str] = None
    phys_base: int = DEFAULT_DDR_BASE
    output_dir: str = DEFAULT_OUTPUT_DIR
    min_free_gb: float = DEFAULT_MIN_FREE_GB
    adc_filename: str = DEFAULT_ADC_FILENAME
    p1_filename: str = DEFAULT_P1_FILENAME
    p2_filename: str = DEFAULT_P2_FILENAME
    csv_chunk_rows: int = DEFAULT_CSV_CHUNK_ROWS
    min_free_mib: int = DEFAULT_MIN_FREE_MIB
    endpoint_timeout: float = 8.0
    config_timeout: float = 10.0
    time_sync_timeout: float = 10.0
    stop_timeout: float = DEFAULT_STOP_TIMEOUT
    release_after_copy: bool = False
    log_level: str = "INFO"
    no_config: bool = False
    status_led: bool = True
    config_source: Optional[str] = None


_VALID_LOG_LEVELS = ("DEBUG", "INFO", "WARNING", "ERROR")
_KNOWN_CONFIG_KEYS = {
    # Linux receiver & storage settings
    "ctrl", "endpoint", "phys_base", "output_dir", "min_free_gb",
    "adc_filename", "p1_filename", "p2_filename", "csv_chunk_rows",
    "min_free_mib", "endpoint_timeout", "config_timeout",
    "time_sync_timeout", "stop_timeout", "release_after_copy",
    "log_level", "no_config", "status_led",
    # M33 runtime configuration
    "channels", "channel_pairs", "input_range_mv", "oversampling",
    "sample_rate_hz", "spi_baud_hz", "capture_mode",
    "records_per_buffer", "inactivity_timeout_ms", "quiet_capture",
}


def _parse_int_auto(value: object, name: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be an integer, got boolean")
    if isinstance(value, int):
        return value
    if isinstance(value, str):
        return int(value.strip(), 0)
    raise ValueError(f"{name} must be an integer or hex string, got {value!r}")


def _load_config_json(explicit_path: Optional[str],
                      default_dir: Optional[pathlib.Path] = None) -> tuple[dict[str, object], Optional[pathlib.Path]]:
    if explicit_path is not None:
        cfg_path = pathlib.Path(explicit_path)
        if not cfg_path.is_file():
            raise FileNotFoundError(f"Config file not found: {cfg_path}")
    else:
        search_dir = default_dir if default_dir is not None else pathlib.Path(__file__).resolve().parent
        candidate = search_dir / DEFAULT_CONFIG_FILENAME
        if not candidate.is_file():
            return {}, None
        cfg_path = candidate

    data = json.loads(cfg_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Config JSON {cfg_path} must be a JSON object")
    return data, cfg_path


def resolve_settings_and_config(
    args: argparse.Namespace,
    default_config_dir: Optional[pathlib.Path] = None,
) -> tuple[AppSettings, RuntimeConfig, list[str]]:
    """Merge built-in defaults < config.json < explicit CLI flags."""
    data, cfg_path = _load_config_json(args.config, default_dir=default_config_dir)
    unknown_keys = sorted(k for k in data.keys() if not k.startswith("_") and k not in _KNOWN_CONFIG_KEYS)

    # 1) Linux receiver & storage settings
    app_vals: dict[str, object] = {
        "ctrl": DEFAULT_CTRL,
        "endpoint": None,
        "phys_base": DEFAULT_DDR_BASE,
        "output_dir": DEFAULT_OUTPUT_DIR,
        "min_free_gb": DEFAULT_MIN_FREE_GB,
        "adc_filename": DEFAULT_ADC_FILENAME,
        "p1_filename": DEFAULT_P1_FILENAME,
        "p2_filename": DEFAULT_P2_FILENAME,
        "csv_chunk_rows": DEFAULT_CSV_CHUNK_ROWS,
        "min_free_mib": DEFAULT_MIN_FREE_MIB,
        "endpoint_timeout": 8.0,
        "config_timeout": 10.0,
        "time_sync_timeout": 10.0,
        "stop_timeout": DEFAULT_STOP_TIMEOUT,
        "release_after_copy": False,
        "log_level": "INFO",
        "no_config": False,
        "status_led": True,
    }
    for key in list(app_vals.keys()):
        if key in data:
            app_vals[key] = data[key]

    cli_overrides = {
        "ctrl": args.ctrl,
        "endpoint": args.endpoint,
        "phys_base": args.phys_base,
        "output_dir": args.output_dir,
        "min_free_gb": args.min_free_gb,
        "adc_filename": args.adc_filename,
        "p1_filename": args.p1_filename,
        "p2_filename": args.p2_filename,
        "csv_chunk_rows": args.csv_chunk_rows,
        "min_free_mib": args.min_free_mib,
        "endpoint_timeout": args.endpoint_timeout,
        "config_timeout": args.config_timeout,
        "time_sync_timeout": args.time_sync_timeout,
        "stop_timeout": args.stop_timeout,
        "release_after_copy": args.release_after_copy,
        "log_level": args.log_level,
        "no_config": args.no_config,
        "status_led": False if args.no_led else None,
    }
    for key, val in cli_overrides.items():
        if val is not None:
            app_vals[key] = val

    log_level = str(app_vals["log_level"]).strip().upper()
    if log_level not in _VALID_LOG_LEVELS:
        raise ValueError(f"log_level must be one of {_VALID_LOG_LEVELS}, got {app_vals['log_level']!r}")

    settings = AppSettings(
        ctrl=str(app_vals["ctrl"]),
        endpoint=None if app_vals["endpoint"] is None else str(app_vals["endpoint"]),
        phys_base=_parse_int_auto(app_vals["phys_base"], "phys_base"),
        output_dir=str(app_vals["output_dir"]),
        min_free_gb=float(app_vals["min_free_gb"]),
        adc_filename=str(app_vals["adc_filename"]),
        p1_filename=str(app_vals["p1_filename"]),
        p2_filename=str(app_vals["p2_filename"]),
        csv_chunk_rows=int(app_vals["csv_chunk_rows"]),
        min_free_mib=int(app_vals["min_free_mib"]),
        endpoint_timeout=float(app_vals["endpoint_timeout"]),
        config_timeout=float(app_vals["config_timeout"]),
        time_sync_timeout=float(app_vals["time_sync_timeout"]),
        stop_timeout=float(app_vals["stop_timeout"]),
        release_after_copy=bool(app_vals["release_after_copy"]),
        log_level=log_level,
        no_config=bool(app_vals["no_config"]),
        status_led=bool(app_vals["status_led"]),
        config_source=str(cfg_path) if cfg_path is not None else None,
    )

    # 2) M33 runtime configuration
    m33_vals: dict[str, object] = {
        "channel_pairs": None,
        "channels": None,
        "input_range_mv": DEFAULT_ADC_INPUT_RANGE_MV,
        "oversampling": 0,
        "sample_rate_hz": 0,
        "spi_baud_hz": DEFAULT_SPI_BAUD_HZ,
        "capture_mode": 1,
        "records_per_buffer": RECORDS_PER_BUFFER,
        "inactivity_timeout_ms": DEFAULT_M33_INACTIVITY_MS,
        "quiet_capture": True,
    }
    for key in list(m33_vals.keys()):
        if key in data:
            m33_vals[key] = data[key]
    if "capture_mode" in data and isinstance(data["capture_mode"], str):
        mode_str = data["capture_mode"].strip().lower()
        if mode_str in ("dma", "edma", "edma2"):
            m33_vals["capture_mode"] = 1
        elif mode_str == "cpu":
            m33_vals["capture_mode"] = 0
        else:
            raise ValueError(f"capture_mode must be 'dma' or 'cpu', got {data['capture_mode']!r}")

    if args.channels is not None:
        m33_vals["channels"] = args.channels
        if args.pairs is None:
            m33_vals["channel_pairs"] = None
    if args.pairs is not None:
        m33_vals["channel_pairs"] = args.pairs
        if args.channels is None:
            m33_vals["channels"] = None
    if args.range is not None:
        m33_vals["input_range_mv"] = args.range
    if args.osr is not None:
        m33_vals["oversampling"] = args.osr
    if args.rate is not None:
        m33_vals["sample_rate_hz"] = args.rate
    if args.spi_baud is not None:
        m33_vals["spi_baud_hz"] = args.spi_baud
    if args.mode is not None:
        m33_vals["capture_mode"] = 1 if args.mode == "dma" else 0
    if args.buf_records is not None:
        m33_vals["records_per_buffer"] = args.buf_records
    if args.m33_inactivity_ms is not None:
        m33_vals["inactivity_timeout_ms"] = args.m33_inactivity_ms
    if args.verbose_m33:
        m33_vals["quiet_capture"] = False

    if m33_vals["channels"] is not None:
        selected_pairs = parse_channels_arg(m33_vals["channels"])  # type: ignore[arg-type]
        if m33_vals["channel_pairs"] is not None and int(m33_vals["channel_pairs"]) != len(selected_pairs):
            raise ValueError(
                f"channel_pairs ({int(m33_vals['channel_pairs'])}) does not match channels count ({len(selected_pairs)})"
            )
    elif m33_vals["channel_pairs"] is not None:
        pair_count = int(m33_vals["channel_pairs"])
        if not (1 <= pair_count <= CHANNEL_PAIRS):
            raise ValueError(f"channel_pairs must be 1..{CHANNEL_PAIRS}, got {pair_count}")
        selected_pairs = tuple(range(pair_count))
    else:
        selected_pairs = DEFAULT_SELECTED_PAIRS

    channel_map = encode_channel_map(selected_pairs)
    flags = CFG_FLAG_QUIET_CAPTURE if bool(m33_vals["quiet_capture"]) else 0
    cfg = RuntimeConfig(
        version=CFG_VERSION,
        channel_pairs=len(selected_pairs),
        input_range_mv=int(m33_vals["input_range_mv"]),
        oversampling=int(m33_vals["oversampling"]),
        sample_rate_hz=int(m33_vals["sample_rate_hz"]),
        spi_baud_hz=int(m33_vals["spi_baud_hz"]),
        capture_mode=int(m33_vals["capture_mode"]),
        records_per_buffer=int(m33_vals["records_per_buffer"]),
        inactivity_timeout_ms=int(m33_vals["inactivity_timeout_ms"]),
        flags=flags,
        channel_map=channel_map,
    )
    cfg.validate()
    return settings, cfg, unknown_keys


def self_test() -> None:
    # 1) Test SESSION_START and PULSE_DATA packet parsing + CRC32.
    base = 2_000_000_000
    ss_payload = SESSION_START_PAYLOAD.pack(base)
    ss_hdr0 = HEADER.pack(MAGIC, MSG_SESSION_START, 1, 0, 0, 0, len(ss_payload), 0, 0)
    ss_crc = zlib.crc32(ss_hdr0 + ss_payload) & 0xFFFFFFFF
    ss_pkt = HEADER.pack(MAGIC, MSG_SESSION_START, 1, 0, 0, 0, len(ss_payload), 0, ss_crc) + ss_payload
    sid, start_c = parse_session_start(ss_pkt)
    assert sid == 1 and start_c == base

    # 2) Build 100 synthetic ADC records and 2 pulses.
    count = 100
    raw = bytearray(count * RECORD_SIZE)
    for i in range(count):
        s = base + i * 10_000
        vals = [16384 if k == 0 else ((i * (k + 1)) % 1000) for k in range(2 * CHANNEL_PAIRS)]
        RECORD.pack_into(raw, i * RECORD_SIZE, s, s + 2800, *vals)
    records = np.frombuffer(raw, dtype=RECORD_DTYPE)
    mapping = DwtClockMapping(1_000_000, base, 200_000_000, 1_797_000_000_000_000_000, 200_000)
    pulses = [(1, base, base + 20_000), (2, base + 450_000, base + 480_000)]

    # 3) Test selectable channel pairs encoding, decoding, validation, and CONFIG_SET/ACK v2.
    assert parse_channels_arg("3") == (3,)
    assert parse_channels_arg("5,2,7") == (5, 2, 7)
    cmap = encode_channel_map((5, 2, 7))
    assert cmap == ((5 << 0) | (2 << 4) | (7 << 8))
    assert decode_channel_map(3, cmap) == (5, 2, 7)

    for bad_arg in ("", "8", "-1", "2,2", "0,1,2,3,4,5,6,7,0", "A2"):
        try:
            parse_channels_arg(bad_arg)
            raise AssertionError(f"Expected ValueError for {bad_arg!r}")
        except ValueError:
            pass

    cfg_sel = RuntimeConfig(channel_pairs=2, channel_map=encode_channel_map((5, 2)))
    cfg_sel.validate()
    pkt = config_set_packet(cfg_sel)
    assert len(pkt) == HEADER.size + 44
    ack_hdr0 = HEADER.pack(MAGIC, MSG_CONFIG_ACK, 0, 0, 0, 0, 44, 0, 0)
    ack_payload = cfg_sel.pack()
    ack_crc = zlib.crc32(ack_hdr0 + ack_payload) & 0xFFFFFFFF
    ack_pkt = HEADER.pack(MAGIC, MSG_CONFIG_ACK, 0, 0, 0, 0, 44, 0, ack_crc) + ack_payload
    ack_status, ack_cfg = parse_config_ack(ack_pkt)
    assert ack_status == 0 and ack_cfg.selected_pairs == (5, 2)

    # 4) Test date-nested TrCount<N> session folders + 3-file CSV writing.
    with __import__("tempfile").TemporaryDirectory() as temp:
        tdir = pathlib.Path(temp)
        fixed_now = dt.datetime(2026, 12, 16, 11, 0, 0, tzinfo=IST_TZ)
        writer = TripleCsvSessionWriter(tdir, DEFAULT_ADC_FILENAME, DEFAULT_P1_FILENAME,
                                        DEFAULT_P2_FILENAME, 32, input_range_volts=5.0,
                                        selected_pairs=(5, 2), min_free_gb=0.0)
        writer.start_new_session(1, base, now=fixed_now)
        expected_tr1 = tdir / "2026" / "December" / "16" / "TrCount1"
        assert writer.session_dir == expected_tr1
        adc_timing = writer.append_adc_records(records, mapping)
        p1_n, p2_n, p_proc_s, p_write_s = writer.append_pulses(pulses, mapping)
        assert p1_n == 1 and p2_n == 1
        assert adc_timing.written == 100 and adc_timing.conversion_total_s >= 0.0
        assert p_proc_s >= 0.0 and p_write_s >= 0.0
        writer.close("test session 1")

        adc_df = pd.read_csv(writer.adc_path)
        p1_df = pd.read_csv(writer.p1_path)
        p2_df = pd.read_csv(writer.p2_path)
        assert tuple(adc_df.columns) == combined_adc_columns_for_selection((5, 2))
        assert tuple(adc_df.columns[-4:]) == ("A5", "B5", "A2", "B2")
        assert tuple(p1_df.columns) == PULSE_COLUMNS
        assert tuple(p2_df.columns) == PULSE_COLUMNS
        assert len(adc_df) == 100 and len(p1_df) == 1 and len(p2_df) == 1
        assert int(adc_df.iloc[-1]["index"]) == 100
        assert abs(float(adc_df.iloc[0]["A5"]) - 2.5) < 1e-6
        assert abs(float(adc_df.iloc[0]["difference"]) - 0.000014) < 1e-9
        assert abs(float(p1_df.iloc[0]["difference"]) - 0.0001) < 1e-9

        writer.start_new_session(2, base + 1_000_000_000, now=fixed_now)
        expected_tr2 = tdir / "2026" / "December" / "16" / "TrCount2"
        assert writer.session_dir == expected_tr2
        writer.close("test session 2")

        # 5) Test chronological oldest-train lookup & file-only pruning (directories kept).
        old1 = tdir / "2025" / "December" / "31" / "TrCount2"
        old2 = tdir / "2026" / "February" / "02" / "TrCount1"
        old3 = tdir / "2026" / "January" / "10" / "TrCount10"
        old4 = tdir / "2026" / "January" / "10" / "TrCount2"
        for d in (old1, old2, old3, old4):
            d.mkdir(parents=True, exist_ok=True)
            (d / "ad7616_data.csv").write_text("dummy\n", encoding="utf-8")

        assert get_oldest_train_folder(tdir) == old1
        assert get_oldest_train_folder(tdir, exclude=old1) == old4

        sim_free = [2.0]

        def fake_free(_p: pathlib.Path) -> float:
            non_empty = sum(1 for d in tdir.rglob("TrCount*") if d.is_dir() and _folder_has_files(d))
            cleared = 6 - non_empty
            return sim_free[0] + cleared * 1.0

        final_free = ensure_storage_available(tdir, min_free_gb=3.5, exclude_dir=expected_tr2,
                                              free_gb_fn=fake_free)
        assert final_free >= 3.5
        assert old1.is_dir() and not _folder_has_files(old1), "Files in 2025/December/31/TrCount2 should be deleted, directory kept"
        assert (tdir / "2025" / "December" / "31").is_dir(), "Parent date directories must be preserved"
        assert old4.is_dir() and not _folder_has_files(old4), "Files in 2026/January/10/TrCount2 should be deleted, directory kept"
        assert old3.is_dir() and _folder_has_files(old3), "Files in 2026/January/10/TrCount10 should remain once threshold is met"
        assert expected_tr2.is_dir() and _folder_has_files(expected_tr2), "Excluded active folder must never be cleared"

        # 6) Test unified config.json auto-discovery and CLI flag overrides.
        cfg_file = tdir / DEFAULT_CONFIG_FILENAME
        cfg_file.write_text(json.dumps({
            "ctrl": "/dev/rpmsg_ctrl0",
            "phys_base": "0xC0001000",
            "output_dir": "/opt/Custom_ADC",
            "min_free_gb": 4.25,
            "log_level": "DEBUG",
            "release_after_copy": True,
            "channels": [2, 5],
            "input_range_mv": 10000,
            "oversampling": 4,
            "capture_mode": "cpu",
            "inactivity_timeout_ms": 8000,
            "quiet_capture": False,
        }), encoding="utf-8")

        parsed_auto = parse_args([])
        s_auto, c_auto, unk = resolve_settings_and_config(parsed_auto, default_config_dir=tdir)
        assert unk == []
        assert s_auto.config_source == str(cfg_file)
        assert s_auto.ctrl == "/dev/rpmsg_ctrl0"
        assert s_auto.output_dir == "/opt/Custom_ADC"
        assert s_auto.min_free_gb == 4.25
        assert s_auto.log_level == "DEBUG"
        assert s_auto.release_after_copy is True
        assert c_auto.selected_pairs == (2, 5)
        assert c_auto.input_range_mv == 10000
        assert c_auto.oversampling == 4
        assert c_auto.capture_mode == 0
        assert c_auto.inactivity_timeout_ms == 8000
        assert c_auto.flags == 0

        # CLI flags override config.json
        parsed_cli = parse_args(["--ctrl", "/dev/rpmsg_ctrl1", "--min-free-gb", "5.0", "--pairs", "3", "--mode", "dma"])
        s_cli, c_cli, _ = resolve_settings_and_config(parsed_cli, default_config_dir=tdir)
        assert s_cli.ctrl == "/dev/rpmsg_ctrl1"
        assert s_cli.min_free_gb == 5.0
        assert s_cli.output_dir == "/opt/Custom_ADC"
        assert c_cli.selected_pairs == (0, 1, 2)
        assert c_cli.capture_mode == 1

        # 7) Test PwmStatusLed 3-color RGB state transitions using mock sysfs pwmchip dirs.
        mock_gb = tdir / "pwmchip0"
        mock_r = tdir / "pwmchip4"
        (mock_gb / "pwm0").mkdir(parents=True, exist_ok=True)
        (mock_gb / "pwm2").mkdir(parents=True, exist_ok=True)
        (mock_r / "pwm2").mkdir(parents=True, exist_ok=True)
        led = PwmStatusLed(gb_chip_path=str(mock_gb), red_chip_path=str(mock_r),
                           blink_interval_s=0.05, active_low=False, enabled=True)
        led.open()
        # Active-high: PWM_PERIOD_NS = ON, 0 = OFF. Red=pwmchip4/pwm2, Green=pwmchip0/pwm0, Blue=pwmchip0/pwm2.
        assert (mock_r / "pwm2" / "duty_cycle").read_text().strip() == str(PWM_PERIOD_NS)
        assert (mock_gb / "pwm0" / "duty_cycle").read_text().strip() == "0"
        assert (mock_gb / "pwm2" / "duty_cycle").read_text().strip() == "0"
        led.set_armed()
        assert (mock_r / "pwm2" / "duty_cycle").read_text().strip() == "0"
        assert (mock_gb / "pwm0" / "duty_cycle").read_text().strip() == str(PWM_PERIOD_NS)
        assert (mock_gb / "pwm2" / "duty_cycle").read_text().strip() == "0"
        led.set_capturing()
        seen_blue = set()
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline and len(seen_blue) < 2:
            val = (mock_gb / "pwm2" / "duty_cycle").read_text().strip()
            if val:
                seen_blue.add(val)
            time.sleep(0.015)
        assert seen_blue == {"0", str(PWM_PERIOD_NS)}, f"Expected Blue blink states, got {seen_blue}"
        assert (mock_r / "pwm2" / "duty_cycle").read_text().strip() == "0"
        assert (mock_gb / "pwm0" / "duty_cycle").read_text().strip() == "0"
        led.close(keep_error=True)
        assert (mock_r / "pwm2" / "duty_cycle").read_text().strip() == str(PWM_PERIOD_NS)
        assert (mock_gb / "pwm0" / "duty_cycle").read_text().strip() == "0"
        assert (mock_gb / "pwm2" / "duty_cycle").read_text().strip() == "0"
        led.close(keep_error=False)
        assert (mock_r / "pwm2" / "duty_cycle").read_text().strip() == "0"
        assert (mock_gb / "pwm0" / "duty_cycle").read_text().strip() == "0"
        assert (mock_gb / "pwm2" / "duty_cycle").read_text().strip() == "0"

        # 8) Test automatic NTP wall-clock jump re-anchoring (+15h 40m step without restart).
        dummy_recv = SharedDdrReceiver(
            RpmsgCharTransport(DEFAULT_CTRL, None, 1.0), writer, DEFAULT_DDR_BASE,
            1.0, 1.0, 1.0, 128, status_led=PwmStatusLed(enabled=False))
        # Simulate boot at 2026-12-17 19:00:00 IST (before NTP sync)
        t0_wall = int(dt.datetime(2026, 12, 17, 19, 0, 0, tzinfo=IST_TZ).timestamp() * 1_000_000_000)
        t0_mono = 10_000_000_000  # 10s uptime
        dummy_recv.mapping = DwtClockMapping(1_000_000, base, 200_000_000, t0_wall, 100_000, t0_mono)
        # 5 seconds later, NTP steps the clock forward to 2026-12-18 10:40:00 IST
        t1_wall = int(dt.datetime(2026, 12, 18, 10, 40, 0, tzinfo=IST_TZ).timestamp() * 1_000_000_000)
        t1_mono = t0_mono + 5_000_000_000
        assert dummy_recv._sync_wall_clock_if_stepped(now_wall_ns=t1_wall, now_mono_ns=t1_mono) is True
        # A DWT sample captured 5 seconds after boot (base + 5 * 200_000_000 cycles) must map to Dec 18 10:40:00 IST
        sample_ns = int(_dwt_to_unix_ns(np.array([base + 5 * 200_000_000], dtype=np.int64), dummy_recv.mapping)[0])
        sample_ist = dt.datetime.fromtimestamp(sample_ns / 1_000_000_000, tz=dt.timezone.utc).astimezone(IST_TZ)
        assert sample_ist.strftime("%Y-%m-%d %H:%M:%S") == "2026-12-18 10:40:00", f"Got {sample_ist}"
        # Subsequent call with no step does not re-anchor
        assert dummy_recv._sync_wall_clock_if_stepped(now_wall_ns=t1_wall + 1_000_000_000, now_mono_ns=t1_mono + 1_000_000_000) is False
        # Per-session fresh wall-clock anchor eliminates long-term DWT-vs-Linux drift
        sess_cycles = base + 86_400 * 200_000_000  # 1 day later
        sess_wall = int(dt.datetime(2026, 12, 19, 10, 40, 0, tzinfo=IST_TZ).timestamp() * 1_000_000_000)
        sess_ist = dummy_recv._anchor_session_clock(sess_cycles, now_wall_ns=sess_wall, now_mono_ns=t1_mono + 86_400_000_000_000)
        assert sess_ist.strftime("%Y-%m-%d %H:%M:%S") == "2026-12-19 10:40:00"
        s2_ns = int(_dwt_to_unix_ns(np.array([sess_cycles + 200_000_000], dtype=np.int64), dummy_recv.mapping)[0])
        s2_ist = dt.datetime.fromtimestamp(s2_ns / 1_000_000_000, tz=dt.timezone.utc).astimezone(IST_TZ)
        assert s2_ist.strftime("%Y-%m-%d %H:%M:%S") == "2026-12-19 10:40:01", f"Got {s2_ist}"

    print("PASS: v11 unified config.json, date-nested TrCount folders, file-only pruning, selectable pairs, timing stats, PWM status LED, and NTP auto-resync")


def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=None,
                        help=f"Path to JSON config file (default: auto-load {DEFAULT_CONFIG_FILENAME} next to this script)")
    parser.add_argument("--ctrl", default=None, help=f"RPMsg control device (default {DEFAULT_CTRL})")
    parser.add_argument("--endpoint", default=None, help="Use an existing endpoint such as /dev/rpmsg3")
    parser.add_argument("--phys-base", type=lambda v: int(v, 0), default=None,
                        help="A55 physical shared DDR base (default 0xC0001000)")
    parser.add_argument("--output-dir", default=None,
                        help=f"Base directory for YYYY/Month/DD/TrCountN folders (default {DEFAULT_OUTPUT_DIR})")
    parser.add_argument("--min-free-gb", type=float, default=None,
                        help=f"Minimum free storage in GiB before pruning oldest TrCount files (default {DEFAULT_MIN_FREE_GB})")
    parser.add_argument("--adc-filename", default=None)
    parser.add_argument("--p1-filename", default=None)
    parser.add_argument("--p2-filename", default=None)
    parser.add_argument("--csv-chunk-rows", type=int, default=None)
    parser.add_argument("--min-free-mib", type=int, default=None,
                        help=f"Hard safety floor in MiB for a single buffer commit (default {DEFAULT_MIN_FREE_MIB})")
    parser.add_argument("--endpoint-timeout", type=float, default=None)
    parser.add_argument("--config-timeout", type=float, default=None)
    parser.add_argument("--time-sync-timeout", type=float, default=None)
    parser.add_argument("--stop-timeout", type=float, default=None)
    parser.add_argument("--release-after-copy", action="store_true", default=None)
    parser.add_argument("--log-level", choices=_VALID_LOG_LEVELS, default=None)
    parser.add_argument("--no-led", action="store_true", default=False,
                        help="Disable onboard RGB PWM status LED (pwmchip4 Red, pwmchip0 Green/Blue)")
    parser.add_argument("--self-test", action="store_true")

    cfg_group = parser.add_argument_group(
        "M33 runtime configuration overrides",
        "Overrides values from config.json (or built-in defaults: 8 pairs, +/-5V, OSR=0, free-running, 12 MHz SPI, eDMA2, 200k buf, 5000 ms inactivity)."
    )
    cfg_group.add_argument("--channels", default=None,
                           help="Comma-separated unique channel pairs from 0..7, e.g. 3 or 2,5,7 (default: 0..7)")
    cfg_group.add_argument("--pairs", type=int, default=None,
                           help="Shorthand for contiguous pairs 0..N-1 (1..8; default 8 when --channels omitted)")
    cfg_group.add_argument("--range", type=int, choices=VALID_RANGES_MV, default=None, help="Input range mV (2500/5000/10000)")
    cfg_group.add_argument("--osr", type=int, choices=VALID_OVERSAMPLING, default=None, help="Oversampling ratio (0..128)")
    cfg_group.add_argument("--rate", type=int, default=None, help="Target sample rate Hz (0 = free-running)")
    cfg_group.add_argument("--spi-baud", type=int, default=None, help="LPSPI3 baud Hz (1000000..12000000)")
    cfg_group.add_argument("--mode", choices=("dma", "cpu"), default=None, help="SPI mode (dma or cpu)")
    cfg_group.add_argument("--buf-records", type=int, default=None, help="Records per DDR buffer (1..200000)")
    cfg_group.add_argument("--m33-inactivity-ms", type=int, default=None, help="Inactivity stop timeout ms (default 5000)")
    cfg_group.add_argument("--verbose-m33", action="store_true", default=None, help="Enable live M33 UART event prints")
    cfg_group.add_argument("--no-config", action="store_true", default=None, help="Skip CONFIG_SET handshake")
    return parser.parse_args(argv)


def main() -> int:
    args = parse_args()
    if args.self_test:
        logging.basicConfig(level=logging.INFO,
                            format="%(asctime)s %(levelname)s: %(message)s",
                            datefmt="%Y-%m-%d %H:%M:%S")
        self_test()
        return 0

    try:
        settings, runtime_cfg, unknown_keys = resolve_settings_and_config(args)
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        logging.basicConfig(level=logging.INFO,
                            format="%(asctime)s %(levelname)s: %(message)s",
                            datefmt="%Y-%m-%d %H:%M:%S")
        LOG.error("Invalid configuration: %s", exc)
        return 2

    logging.basicConfig(level=getattr(logging, settings.log_level),
                        format="%(asctime)s %(levelname)s: %(message)s",
                        datefmt="%Y-%m-%d %H:%M:%S")
    if settings.config_source:
        LOG.info("Loaded config: %s", settings.config_source)
    else:
        LOG.info("No config.json found next to script; using built-in defaults + CLI flags")
    if unknown_keys:
        LOG.warning("Ignoring unknown config.json key(s): %s", ", ".join(unknown_keys))

    if not sys.platform.startswith("linux"):
        LOG.error("This receiver requires Linux rpmsg_char and /dev/mem")
        return 2

    writer = TripleCsvSessionWriter(pathlib.Path(settings.output_dir),
                                    settings.adc_filename, settings.p1_filename, settings.p2_filename,
                                    settings.csv_chunk_rows,
                                    input_range_volts=runtime_cfg.input_range_volts,
                                    selected_pairs=runtime_cfg.selected_pairs,
                                    min_free_gb=settings.min_free_gb)
    transport = RpmsgCharTransport(settings.ctrl, settings.endpoint, settings.endpoint_timeout)
    status_led = PwmStatusLed(enabled=settings.status_led)
    receiver = SharedDdrReceiver(transport, writer, settings.phys_base,
                                 settings.endpoint_timeout, settings.time_sync_timeout,
                                 settings.stop_timeout, settings.min_free_mib,
                                 settings.release_after_copy,
                                 runtime_config=runtime_cfg,
                                 send_config=not settings.no_config,
                                 config_timeout=settings.config_timeout,
                                 status_led=status_led)

    def _request_stop(_signum, _frame):
        receiver.request_stop()

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)
    result = 1
    had_error = False
    try:
        result = receiver.run()
    except Exception as exc:
        had_error = True
        status_led.set_error()
        LOG.error("Receiver failed: %s", exc)
    finally:
        if writer.is_open():
            writer.close("receiver shutdown")
        receiver.close(keep_error_led=had_error)
        transport.close()
    return result


if __name__ == "__main__":
    raise SystemExit(main())

