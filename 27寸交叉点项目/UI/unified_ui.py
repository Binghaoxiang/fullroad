#!/usr/bin/env python3
"""Unified product/debug monitor for the eight-edge optical film.

This program deliberately contains no signal-processing or positioning
algorithm. It validates and decodes firmware frames, converts sensor indices
to display coordinates, and draws firmware-provided values unchanged.

The UI displays firmware waveform layers with explicit provenance. Optional
single-board observations are leased and never change product processing. Range overlays
have display-only persistence confirmation; product validity stays in firmware.
"""
from __future__ import annotations

import os
os.environ.setdefault("PYQTGRAPH_QT_LIB", "PyQt5")

import math
import json
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Dict, Optional

# Keep shared capture/analysis geometry in the project root.  This makes the
# UI self-locating when it is launched from the UI directory or a shortcut.
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

try:
    import numpy as np
    import pyqtgraph as pg
    from PyQt5.QtCore import QDateTime, QRectF, QSettings, Qt, QTimer, pyqtSignal
    from PyQt5.QtGui import QFont
    from PyQt5.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QGroupBox,
        QDoubleSpinBox, QFileDialog, QGridLayout, QHBoxLayout, QHeaderView, QLabel, QMainWindow, QPushButton, QSpinBox,
        QGraphicsRectItem, QMessageBox, QStatusBar, QTableWidget, QTableWidgetItem, QTabWidget,
        QVBoxLayout, QWidget,
    )
except ImportError as exc:
    raise SystemExit(
        "缺少综合UI运行依赖。请安装: numpy pyserial PyQt5 pyqtgraph\n"
        f"原始错误: {exc}"
    ) from exc

from board_layout import EDGE_ORDER, EDGE_SENSORS, SEG_BOARDS

try:
    import serial
    from serial.tools import list_ports
    SERIAL_OK = True
except ImportError:
    serial = None
    list_ports = None
    SERIAL_OK = False

try:
    import pyautogui
    MOUSE_OK = True
except ImportError:
    pyautogui = None
    MOUSE_OK = False

SCREEN_W = 599.0
SCREEN_H = 352.0
OUTER_OFFSET = 25.0
ASSEMBLY_W = SCREEN_W + 2.0 * OUTER_OFFSET
ASSEMBLY_H = SCREEN_H + 2.0 * OUTER_OFFSET
# Coordinate origin is the lower-left corner of the 599 x 352 mm active
# display.  Detector PCB origins are independent: in the extended-groove
# layout all four long-edge PCB assemblies begin about 25 mm to the left of
# x=0 and end about 25 mm to the right of x=599.
BAUD_DEFAULT = "460800"

DIAG_HEADER = b"\xaa\x56"
LEGACY_HEADER = b"\xaa\x55"
FOOTER = b"\xfe\xfd"
FAST_HEADER = b"\xaa\x58"
CHUNK_HEADER = b"\xaa\x57"
FAST_FRAME_LEN = 38
CHUNK_MAX_BYTES = 128
DIAG_VERSION = 11
DIAG_TYPE_SNAPSHOT = 1
CMD_VERSION = 2
DIAG_FIXED_HEADER = 34
POS_FRAME_LEN = 14
MAX_DIAG_FRAME = 65535

FLAG_BEFORE = 1 << 0
FLAG_PROCESSED = 1 << 1
FLAG_CENTROIDS = 1 << 2
FLAG_POSITION = 1 << 3
FLAG_POSITION_DEBUG = 1 << 4
FLAG_CANDIDATES = 1 << 5
FLAG_PARAMS = 1 << 6
FLAG_TIMING = 1 << 7
FLAG_BOARD_DIAGNOSTIC = 1 << 8
FLAG_INCIDENCE = 1 << 9
FLAG_DIRECT_PAIR = 1 << 10

GEOMETRY_SIDES = ("上内外", "下内外", "左内外", "右内外")
GEOMETRY_REASONS = ("真实交点有效", "缺少左右有效边对", "缺少上下有效边对",
                    "两线夹角小于1°，无法稳定求交", "交点计算无效", "真实交点在有效屏幕外，停止报点")
MAX_CANDIDATES = 4
CALIB_MAX_POINTS = 16
DETECTOR_PITCH_MM = 6.0
PCB_NOMINAL_MM = {50: 300.0, 58: 350.0}
PCB_FIRST_DETECTOR_MM = {50: 3.0, 58: 4.0}

# Standard 7 x 3 subset of the original 9 x 5 grid.  No new coordinates are
# introduced: endpoints and the two-PCB seam neighbourhood are retained.
CALIB_GRID_X = (30.0, 95.0, 225.0, 290.0, 355.0, 485.0, 550.0)
CALIB_GRID_Y = (30.0, 160.0, 290.0)

EDGE_LABELS = {
    "up": "外上 UP", "down": "外下 DOWN",
    "left": "外左 LEFT", "right": "外右 RIGHT",
    "in_up": "内上 IN_UP", "in_down": "内下 IN_DOWN",
    "in_left": "内左 IN_LEFT", "in_right": "内右 IN_RIGHT",
}

EDGE_COLORS = {
    "up": "#29b6f6", "down": "#26c6da", "left": "#ab47bc", "right": "#5c6bc0",
    "in_up": "#ffca28", "in_down": "#ff7043", "in_left": "#ec407a", "in_right": "#9ccc65",
}


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class CentroidValue:
    position: float
    peak: float
    valid: bool


@dataclass(frozen=True)
class PositionDebug:
    x_line: float
    y_line: float
    have_x: bool
    have_y: bool
    x_cross_out: float
    y_cross_out: float
    cross_out_valid: bool
    cross_source: int
    cross_lines: int
    cross_conf: float
    cross_diff: float
    lines: tuple[tuple[float, float, float, float], ...] = ()
    line_valid_mask: int = 0


@dataclass(frozen=True)
class CandidateValue:
    position: float
    peak: float
    width: float
    quality: float
    valid: bool


@dataclass(frozen=True)
class SelectionValue:
    selected: tuple[int, ...]
    mode: int
    support_mask: int
    confidence: float
    score: float
    residual: float
    x: float
    y: float


@dataclass(frozen=True)
class RuntimeValues:
    centroid_filter: bool
    position_filter: bool
    centroid_threshold: float
    position_outlier_mm: float
    cross_min_conf: float
    position_jump_mm: float
    edge_min: tuple[float, ...] = ()
    edge_max: tuple[float, ...] = ()
    calibration_samples: tuple[int, ...] = ()
    calibration_state: int = 0
    calibration_valid_mask: int = 0
    calibration_point_count: tuple[int, ...] = ()
    calibration_last_samples: tuple[int, ...] = ()
    calibration_pending: int = 0
    calibration_requested: int = 0
    calibration_rms: tuple[float, ...] = ()
    calibration_raw: tuple[tuple[float, ...], ...] = ()
    calibration_mm: tuple[tuple[float, ...], ...] = ()


@dataclass(frozen=True)
class TimingValues:
    master_edge: int
    master_segment: int
    period_us: int
    local_scan_us: int
    previous_pack_us: int
    baud: int
    stages_us: tuple[int, ...]
    boards: tuple[tuple[int, int, int, int, int, int], ...]
    acquisition_us: tuple[int, ...] = ()
    output_sequence: int = 0
    output_us: int = 0
    output_flags: int = 0
    board_phases_us: tuple[tuple[int, ...], ...] = ()
    fine_us: tuple[int, ...] = ()
    output_pack_us: int = 0
    output_start_us: int = 0
    output_tx_us: int = 0
    scan_meta: tuple[tuple[int, ...], ...] = ()


@dataclass(frozen=True)
class BoardObservation:
    edge: int
    segment: int
    count: int
    cycle: int
    status: int
    mode: int
    mask: int
    before: np.ndarray
    after: np.ndarray

    @property
    def complete(self) -> bool:
        return bool(self.status & 2)


@dataclass(frozen=True)
class IncidenceValue:
    valid: bool
    azimuth_valid: bool
    reason: int
    h_side: int
    v_side: int
    pair_mask: int
    modes: tuple[int, int, int]
    settings: tuple[float, ...]
    pair_reasons: tuple[int, ...]
    pairs: tuple[tuple[float, ...], ...]
    result: tuple[float, ...]


@dataclass(frozen=True)
class DirectPairValue:
    mode: int
    reason: int
    h_side: int
    v_side: int
    angles: tuple[float, float, float]


@dataclass(frozen=True)
class Snapshot:
    received_at: float
    sequence: int
    tick_ms: int
    flags: int
    before: Dict[str, np.ndarray]
    processed: Dict[str, np.ndarray]
    centroids: Dict[str, CentroidValue]
    mapped_mm: Dict[str, float]
    position: tuple[float, float, bool]
    debug: Optional[PositionDebug]
    candidates: Dict[str, tuple[CandidateValue, ...]]
    selection: Optional[SelectionValue]
    params: Optional[RuntimeValues]
    edge_seen_mask: int
    frame_bytes: int
    timing: Optional[TimingValues] = None
    decoded_mono: float = 0.0
    decode_ms: float = 0.0
    protocol_version: int = 0
    fast_position: bool = False
    fast_flags: int = 0
    compute_us: int = 0
    output_sequence: int = 0
    output_us: int = 0
    output_flags: int = 0
    observation: Optional[BoardObservation] = None
    incidence: Optional[IncidenceValue] = None
    geometry: Optional[DirectPairValue] = None


def split_layer(values: np.ndarray, lengths: list[int]) -> Dict[str, np.ndarray]:
    result: Dict[str, np.ndarray] = {}
    offset = 0
    for edge, count in zip(EDGE_ORDER, lengths):
        result[edge] = values[offset:offset + count].copy()
        offset += count
    return result


def decode_diagnostic(frame: bytes) -> Snapshot:
    decode_start = time.perf_counter()
    if len(frame) < DIAG_FIXED_HEADER + 4 or frame[:2] != DIAG_HEADER or frame[-2:] != FOOTER:
        raise ValueError("diagnostic framing")
    version, kind, payload_len = struct.unpack_from("<BBH", frame, 2)
    if version not in (4, 5, 6, 7, 8, 9, 10, DIAG_VERSION) or kind != DIAG_TYPE_SNAPSHOT:
        raise ValueError(f"unsupported diagnostic frame v{version}/type{kind}")
    expected = DIAG_FIXED_HEADER + payload_len + 4
    if len(frame) != expected:
        raise ValueError("diagnostic length")
    stored_crc = struct.unpack_from("<H", frame, len(frame) - 4)[0]
    if crc16_ccitt(frame[2:-4]) != stored_crc:
        raise ValueError("diagnostic CRC")

    sequence, tick_ms, flags = struct.unpack_from("<IIH", frame, 6)
    edge_count = frame[16]
    edge_seen_mask = frame[17]
    if edge_count != len(EDGE_ORDER):
        raise ValueError(f"edge count {edge_count}")
    lengths = list(struct.unpack_from("<8H", frame, 18))
    if any(n <= 0 or n > 512 for n in lengths):
        raise ValueError("edge length")

    offset = DIAG_FIXED_HEADER
    total = sum(lengths)
    before: Dict[str, np.ndarray] = {}
    processed: Dict[str, np.ndarray] = {}
    centroids: Dict[str, CentroidValue] = {}
    mapped_mm: Dict[str, float] = {}
    position = (0.0, 0.0, False)
    debug: Optional[PositionDebug] = None
    candidates: Dict[str, tuple[CandidateValue, ...]] = {}
    selection: Optional[SelectionValue] = None
    params: Optional[RuntimeValues] = None

    if flags & FLAG_BEFORE:
        before_values = np.frombuffer(frame, dtype="<u2", count=total, offset=offset)
        before = split_layer(before_values, lengths)
        offset += total * 2
    if flags & FLAG_PROCESSED:
        processed_values = np.frombuffer(frame, dtype="<u2", count=total, offset=offset)
        processed = split_layer(processed_values, lengths)
        offset += total * 2
    if flags & FLAG_CENTROIDS:
        for edge in EDGE_ORDER:
            pos, peak, valid = struct.unpack_from("<ffB", frame, offset)
            centroids[edge] = CentroidValue(pos, peak, bool(valid))
            offset += 9
        mapped_values = struct.unpack_from("<8f", frame, offset)
        offset += 8 * 4
        mapped_mm = {edge: mapped_values[i] for i, edge in enumerate(EDGE_ORDER)}
    if flags & FLAG_POSITION:
        x, y, valid = struct.unpack_from("<ffB", frame, offset)
        position = (x, y, bool(valid))
        offset += 9
    if flags & FLAG_POSITION_DEBUG:
        values = struct.unpack_from("<ffBBffBBBff", frame, offset)
        offset += 29
        line_values = struct.unpack_from("<16f", frame, offset)
        offset += 64
        line_mask = frame[offset]
        offset += 1
        lines = tuple(tuple(line_values[i:i + 4]) for i in range(0, 16, 4))
        debug = PositionDebug(
            values[0], values[1], bool(values[2]), bool(values[3]),
            values[4], values[5], bool(values[6]), values[7], values[8], values[9], values[10],
            lines, line_mask,
        )
    if flags & FLAG_CANDIDATES:
        counts = frame[offset:offset + len(EDGE_ORDER)]
        offset += len(EDGE_ORDER)
        all_candidates = {}
        for edge_index, edge in enumerate(EDGE_ORDER):
            values = []
            for candidate_index in range(MAX_CANDIDATES):
                pos, peak, width, quality, valid = struct.unpack_from("<ffffB", frame, offset)
                offset += 17
                if candidate_index < counts[edge_index]:
                    values.append(CandidateValue(pos, peak, width, quality, bool(valid)))
            all_candidates[edge] = tuple(values)
        candidates = all_candidates
        selected = tuple(frame[offset:offset + len(EDGE_ORDER)])
        offset += len(EDGE_ORDER)
        mode, support_mask, confidence, score, residual, sx, sy = struct.unpack_from("<BBfffff", frame, offset)
        offset += 22
        selection = SelectionValue(selected, mode, support_mask, confidence, score, residual, sx, sy)
    if flags & FLAG_PARAMS:
        cf, pf, calibration_state, calibration_valid_mask, threshold, outlier, confidence, jump = struct.unpack_from("<BBBBffff", frame, offset)
        edge_min = struct.unpack_from("<8f", frame, offset + 20)
        edge_max = struct.unpack_from("<8f", frame, offset + 52)
        samples = tuple(frame[offset + 84:offset + 92])
        point_count = tuple(frame[offset + 92:offset + 100])
        if any(n > CALIB_MAX_POINTS for n in point_count):
            raise ValueError("calibration point count")
        last_samples = tuple(frame[offset + 100:offset + 108])
        pending, requested = struct.unpack_from("<BB", frame, offset + 108)
        calibration_rms = struct.unpack_from("<8f", frame, offset + 112)
        raw_flat = struct.unpack_from(f"<{8 * CALIB_MAX_POINTS}f", frame, offset + 144)
        mm_flat = struct.unpack_from(f"<{8 * CALIB_MAX_POINTS}f", frame, offset + 656)
        raw_nodes = tuple(tuple(raw_flat[e * CALIB_MAX_POINTS:e * CALIB_MAX_POINTS + point_count[e]])
                          for e in range(len(EDGE_ORDER)))
        mm_nodes = tuple(tuple(mm_flat[e * CALIB_MAX_POINTS:e * CALIB_MAX_POINTS + point_count[e]])
                         for e in range(len(EDGE_ORDER)))
        offset += 1168
        params = RuntimeValues(bool(cf), bool(pf), threshold, outlier, confidence, jump,
                               edge_min, edge_max, samples, calibration_state,
                               calibration_valid_mask, point_count, last_samples,
                               pending, requested, calibration_rms, raw_nodes, mm_nodes)
    timing = None
    if flags & FLAG_TIMING:
        if version < 5 or offset + 56 > len(frame) - 4:
            raise ValueError("timing header")
        schema, count, master_edge, master_seg = struct.unpack_from("<4B", frame, offset)
        if schema != (4 if version >= 8 else 3 if version >= 7 else 2 if version >= 6 else 1) or count != 12 or master_edge >= 8 or master_seg >= 2:
            raise ValueError("timing schema/board count")
        header_size, board_size = (108, 44) if schema == 4 else (108, 40) if schema == 3 else (68, 16) if schema == 2 else (56, 12)
        if offset + header_size + count * board_size > len(frame) - 4:
            raise ValueError("timing length")
        period, scan, pack, baud = struct.unpack_from("<4I", frame, offset + 4)
        stages = struct.unpack_from("<9I", frame, offset + 20)
        output = struct.unpack_from("<3I", frame, offset + 56) if schema >= 2 else (0, 0, 0)
        output_extra = struct.unpack_from("<3I", frame, offset + 68) if schema >= 3 else (0, 0, 0)
        fine = struct.unpack_from("<7I", frame, offset + 80) if schema >= 3 else ()
        offset += header_size
        boards = tuple(struct.unpack_from("<4B2I", frame, offset + board_size * i)
                       for i in range(count))
        acquisition = tuple(struct.unpack_from("<I", frame, offset + board_size * i + 12)[0]
                            for i in range(count)) if schema >= 2 else ()
        phases = tuple(struct.unpack_from("<6I", frame, offset + board_size * i + 16)
                       for i in range(count)) if schema >= 3 else ()
        scan_meta = tuple(struct.unpack_from("<4B", frame, offset + board_size*i + 40)
                          for i in range(count)) if schema == 4 else ()
        if scan_meta and any(scanned > boards[i][2] or cycles not in (0, 2, 4) or
                             mode & ~15 or reserved
                             for i, (scanned, cycles, mode, reserved) in enumerate(scan_meta)):
            raise ValueError("scan metadata")
        keys = [(b[0], b[1]) for b in boards]
        if (len(set(keys)) != count or
                any(e >= 8 or seg >= len(SEG_BOARDS[EDGE_ORDER[e]]) or n not in (50, 58)
                    for e, seg, n, status, first, last in boards)):
            raise ValueError("timing board layout")
        offset += count * board_size
        timing = TimingValues(master_edge, master_seg, period, scan, pack, baud, stages, boards,
                              acquisition, *output, phases, fine, *output_extra, scan_meta)
    observation = None
    if flags & FLAG_BOARD_DIAGNOSTIC:
        if version < 9 or offset + 16 > len(frame)-4:
            raise ValueError("board observation header")
        schema, edge, seg, n, cycle, status, mode, mask = struct.unpack_from("<BBBBHBBQ", frame, offset)
        offset += 16
        if schema != 1 or status & ~7 or mode & ~15:
            raise ValueError("board observation schema/flags")
        if status & 1:
            if (edge >= 8 or seg >= len(SEG_BOARDS[EDGE_ORDER[edge]]) or
                    n != SEG_BOARDS[EDGE_ORDER[edge]][seg] or mask >> n):
                raise ValueError("board observation layout")
        elif n or edge != 255 or status or mask:
            raise ValueError("inactive board observation")
        if offset + n*4 > len(frame)-4:
            raise ValueError("board observation length")
        before_board = np.frombuffer(frame, dtype="<u2", count=n, offset=offset).copy()
        after_board = np.frombuffer(frame, dtype="<u2", count=n, offset=offset+n*2).copy()
        offset += n*4
        observation = BoardObservation(edge, seg, n, cycle, status, mode, mask, before_board, after_board)
    if version >= 9 and observation is None:
        raise ValueError("board observation capability missing")
    incidence = None
    if flags & FLAG_INCIDENCE:
        if version < 10 or offset + 172 > len(frame)-4:
            raise ValueError("incidence length/version")
        schema, valid, azvalid, reason, hs, vs, mask, reserved = struct.unpack_from("<8B",frame,offset)
        hm,vm,mapping,reserved2 = struct.unpack_from("<4B",frame,offset+8)
        settings = struct.unpack_from("<9f",frame,offset+12)
        pair_reasons = struct.unpack_from("<4B",frame,offset+48)
        pairs = tuple(struct.unpack_from("<6f",frame,offset+52+i*24) for i in range(4))
        result = struct.unpack_from("<6f",frame,offset+148)
        if (schema!=1 or valid>1 or azvalid>1 or reason>3 or hs not in (2,3,255) or vs not in (0,1,255) or
                mask&~15 or reserved or reserved2 or hm>2 or vm>2 or mapping>1 or
                any(x>5 for x in pair_reasons) or any(not math.isfinite(x) for x in settings)):
            raise ValueError("incidence metadata")
        if (not 1<=settings[0]<=2.5 or not 1<=settings[1]<=3 or
                any(not 1<=x<=89.9 for x in settings[2:4]) or not 0<=settings[4]<=1 or
                any(abs(x)>100 for x in settings[5:])):
            raise ValueError("incidence parameters")
        if any(bool(mask&(1<<i)) != (pair_reasons[i]==0) or
               (pair_reasons[i]==0 and not all(math.isfinite(x) for x in pairs[i])) for i in range(4)):
            raise ValueError("incidence pair state")
        if (valid and (reason or hs==255 or vs==255 or not mask&(1<<hs) or not mask&(1<<vs) or
                       not all(math.isfinite(x) for x in result[:5]) or not 0<=result[2]<=90.001 or
                       any(abs(x)>90.001 for x in result[3:5]))) or (azvalid and (not valid or not math.isfinite(result[5]))):
            raise ValueError("incidence result state")
        incidence=IncidenceValue(bool(valid),bool(azvalid),reason,hs,vs,mask,(hm,vm,mapping),settings,pair_reasons,pairs,result)
        offset+=172
    if version>=10 and incidence is None:
        raise ValueError("incidence missing")
    geometry = None
    if flags & FLAG_DIRECT_PAIR:
        if version < 11 or offset+16 > len(frame)-4:
            raise ValueError("direct pair length/version")
        mode, reason, hs, vs, ha, va, ca = struct.unpack_from("<4B3f",frame,offset)
        if mode>1 or reason>5 or hs not in (2,3,255) or vs not in (0,1,255):
            raise ValueError("direct pair metadata")
        if mode and (incidence is None or (hs,vs)!=(incidence.h_side,incidence.v_side) or
                     (hs!=255 and not math.isfinite(ha)) or (vs!=255 and not math.isfinite(va))):
            raise ValueError("direct pair source")
        if mode and reason==0 and (hs==255 or vs==255 or not math.isfinite(ca) or not 1<=ca<=90.001):
            raise ValueError("direct pair result")
        geometry = DirectPairValue(mode,reason,hs,vs,(ha,va,ca))
        offset += 16
    if version>=11 and geometry is None:
        raise ValueError("direct pair missing")
    if version >= 5 and timing is None:
        raise ValueError("timing missing")
    if offset != len(frame) - 4:
        raise ValueError("diagnostic payload layout")

    return Snapshot(time.time(), sequence, tick_ms, flags, before, processed,
                    centroids, mapped_mm, position, debug, candidates, selection, params,
                    edge_seen_mask, len(frame), timing, time.perf_counter(),
                    (time.perf_counter() - decode_start) * 1000.0, version, observation=observation, incidence=incidence, geometry=geometry)


def decode_fast_position(frame: bytes) -> Snapshot:
    start = time.perf_counter()
    if (len(frame) != FAST_FRAME_LEN or frame[:2] != FAST_HEADER or
            frame[2:4] != bytes((1, 30)) or frame[-2:] != FOOTER or
            crc16_ccitt(frame[2:-4]) != struct.unpack_from("<H", frame, len(frame)-4)[0]):
        raise ValueError("fast position framing/CRC")
    seq, tick, x, y, flags, compute, out_seq, out_us, out_flags = struct.unpack_from("<IIffBIIIB", frame, 4)
    if flags & ~3 or out_flags & ~7:
        raise ValueError("fast position flags")
    return Snapshot(time.time(), seq, tick, FLAG_POSITION, {}, {}, {}, {},
                    (x, y, bool(flags & 1)), None, {}, None, None, 0, len(frame),
                    decoded_mono=time.perf_counter(), decode_ms=(time.perf_counter()-start)*1000,
                    fast_position=True, fast_flags=flags, compute_us=compute,
                    output_sequence=out_seq, output_us=out_us, output_flags=out_flags)


def decode_position(frame: bytes) -> Snapshot:
    if len(frame) != POS_FRAME_LEN or frame[:2] != LEGACY_HEADER or frame[-2:] != FOOTER:
        raise ValueError("position framing")
    checksum = 0
    for value in frame[2:11]:
        checksum ^= value
    if checksum != frame[11]:
        raise ValueError("position checksum")
    x, y, valid = struct.unpack_from("<ffB", frame, 2)
    return Snapshot(time.time(), 0, 0, FLAG_POSITION, {}, {}, {}, {},
                    (x, y, bool(valid)), None, {}, None, None, 0, len(frame))


class TimedPlotWidget(pg.PlotWidget):
    """Measure actual Qt paint execution, without claiming monitor scanout."""
    painted = pyqtSignal(object)

    def paintEvent(self, event):
        start = time.perf_counter()
        super().paintEvent(event)
        end = time.perf_counter()
        pending = getattr(self, "pending_timing", None)
        if pending is not None:
            self.pending_timing = None
            snapshot, entered, updated = pending
            self.painted.emit((snapshot.sequence, snapshot.decode_ms,
                               max(0.0, entered-snapshot.decoded_mono)*1000,
                               (updated-entered)*1000, (start-updated)*1000,
                               (end-start)*1000, (end-snapshot.decoded_mono)*1000))


class TimingPanel(QWidget):
    """Measured pipeline costs; unknown timings are never filled with estimates."""
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        self.summary = QLabel("等待计时数据；目标：新坐标报出延迟 ≤ 10 ms")
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)
        self.output = QLabel("等待上一帧串口完成计时")
        self.output.setWordWrap(True)
        layout.addWidget(self.output)
        self.ui_output = QLabel("UI显示耗时：等待坐标画布完成绘制")
        self.ui_output.setWordWrap(True)
        layout.addWidget(self.ui_output)
        self.pages = QTabWidget()
        self.table = QTableWidget(0, 12)
        headers = ["板 / 段", "总数/采样/周期", "MUX/建立", "ADC丢弃", "采样窗口", "解调运算",
                   "板端后处理", "采集合计", "段内镜像", "CAN收包跨度*", "同步→到齐*", "状态"]
        self.table.setHorizontalHeaderLabels(headers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setToolTip("所有耗时单位：ms；扫描和处理在各板自行测量。CAN列是主控接收观测，不是纯物理线传输时间。")
        self.pages.addTab(self.table, "12板采集与通信（ms）")
        self.stage_table = QTableWidget(0, 3)
        self.stage_table.setHorizontalHeaderLabels(["处理环节", "实测耗时（ms）", "范围 / 对应帧"])
        self.stage_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.stage_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.pages.addTab(self.stage_table, "主控计算与串口（ms）")
        layout.addWidget(self.pages, 1)
        self.notes = QLabel(
            "板端：MUX/建立 → ADC丢弃 → ADC采样窗口 → 解调运算 → 平滑/基线/门控 → 镜像 → CAN上传。"
            "采集合计不含镜像和CAN；合计与分项之差为循环、计时等开销。计时含抢占中断时间。12板并行，不能相加。\n"
            "*CAN收包跨度=首包至末包被主控处理的间隔；同步→到齐含板端与总线等待，不能当成纯CAN发送。"
            "新版同步/波形带轮次号；ROI未采样通道在波形中以0占位，不代表已测无光。旧版未知分项显示—。\n"
            "串口组帧/发送/总耗时为最近完成的输出包实测，标有帧号；总耗时起点是主控发起同步，终点是串口TC中断，"
            "不含激光变化等待下一轮、滤波动态滞后、USB和屏幕刷新。详细计时与诊断上传本身也有开销；≤10ms目标尚未达成。")
        self.notes.setWordWrap(True)
        layout.addWidget(self.notes)

    @staticmethod
    def _ms(value):
        return f"{value/1000:.3f}" if value is not None and value != 0xffffffff else "—"

    def update_fast_position(self, snapshot):
        state = "保持旧交点" if snapshot.fast_flags & 2 else "新交点有效" if snapshot.position[2] else "无有效交点"
        self.summary.setText(f"实时坐标帧 {snapshot.sequence}：同步→交点处理结束 "
                             f"{snapshot.compute_us/1000:.3f} ms　{state}；下表为后台诊断帧，ROI外0为未采样占位")
        if snapshot.output_flags & 1:
            label = "保持旧坐标" if snapshot.output_flags & 4 else "有效坐标" if snapshot.output_flags & 2 else "无效状态"
            self.output.setText(f"坐标包报出完成：帧 {snapshot.output_sequence}，"
                                f"{snapshot.output_us/1000:.3f} ms（同步→坐标包TC）；{label}")

    def invalidate(self, text="数据中断；表格仅保留历史值"):
        self.summary.setText(text)
        self.output.setText("非实时：等待新数据")
        for row in range(self.table.rowCount()):
            self.table.setItem(row, 11, QTableWidgetItem("历史值"))

    def update_snapshot(self, snapshot, baud):
        t = snapshot.timing
        if t is None:
            self.invalidate("主控未提供时序数据，请更新主控")
            self.table.setRowCount(0)
            self.stage_table.setRowCount(0)
            return
        s, f = t.stages_us, t.fine_us
        held = bool(snapshot.debug and snapshot.debug.cross_source == 2)
        status = "保持旧交点" if held else "新交点有效" if snapshot.position[2] else "无有效交点"
        self.summary.setText(f"本轮 {snapshot.sequence}：同步→交点处理结束 {s[7]/1000:.3f} ms　"
                             f"周期 {t.period_us/1000:.3f} ms　状态：{status}")
        if t.output_flags & 1:
            current = bool(t.output_flags & 2) and not bool(t.output_flags & 4)
            result = "保持旧交点" if t.output_flags & 4 else "含有效坐标" if current else "无有效交点"
            target = ("本次同步→输出≤10ms" if t.output_us <= 10000 else "超过10ms") if current else "不作新报点评判"
            self.output.setText(f"已发送帧 {t.output_sequence}：同步→串口完成 {t.output_us/1000:.3f} ms　"
                                f"{result}；{target}（尚未包含采样等待和动态滞后）")
        else:
            self.output.setText("串口完成：等待首个有效完成记录；旧固件不提供的分项显示—")
        self.table.setRowCount(len(t.boards))
        for row, (edge, seg, n, flags, first, last) in enumerate(t.boards):
            local, done = bool(flags & 4), bool(flags & 2)
            total = t.acquisition_us[row] if t.acquisition_us else t.local_scan_us if local else None
            measured = done and ((flags & 8) if t.acquisition_us else local)
            detail = bool(flags & 16) and bool(t.board_phases_us) and done
            phases = t.board_phases_us[row] if detail else (None,)*6
            span = last-first if done and not local and last>=first else None
            label = "主控实测" if local else "从板实测"
            state = label if detail else label+"·缺分项" if measured else "未提供计时" if done else "未收到完整波形"
            count_text = str(n)
            if t.scan_meta:
                scanned, cycles, mode, _ = t.scan_meta[row]
                count_text = f"{n}/{scanned}/{cycles}周期" if done else f"{n}/—/—"
                state += "·全扫" if mode & 4 else "·ROI" if mode & 1 else "·搜索" if mode & 2 else ""
            cells = [f"{EDGE_LABELS[EDGE_ORDER[edge]]} / {seg}", count_text,
                     *(self._ms(v) for v in phases[:5]), self._ms(total) if measured else "—",
                     self._ms(phases[5]), self._ms(span), self._ms(last) if done else "—", state]
            for col, text in enumerate(cells):
                self.table.setItem(row, col, QTableWidgetItem(text))
        scope = f"本轮 {snapshot.sequence}"
        rows = []
        def stage(label, start, end):
            rows.append((label, end-start if start is not None and end is not None else None, scope))
        stage("同步发送/本地采集准备", 0, s[1])
        rows.append(("主控本地采集（与从板并行）", t.local_scan_us, scope))
        stage("本地结束后等CAN/检查到齐", s[2], s[3])
        if f:
            stage("复制/清空缺失数据", s[3], f[0])
            stage("整边波形滤波", f[0], f[1])
            stage("整边镜像/处理收尾", f[1], s[4])
            stage("质心提取", s[4], f[2])
            stage("质心时间稳定", f[2], s[5])
            stage("候选峰提取", s[5], f[3])
            stage("标定采点状态更新", f[3], f[4])
            stage("候选选择（诊断）", f[4], f[5])
            stage("坐标映射/选线/求交", f[5], f[6])
            stage("结果整理/边界检查", f[6], s[6])
        else:
            stage("复制/波形/镜像（旧版合项）", s[3], s[4])
            stage("质心提取/稳定（旧版合项）", s[4], s[5])
            stage("候选/映射/求交（旧版合项）", s[5], s[6])
        stage("交点滤波/异常保护", s[6], s[7])
        stage("串口同步等待（坐标优先模式应接近0）", s[7], s[8])
        previous = f"已发送帧 {t.output_sequence}"
        detailed_output = bool(f) and bool(t.output_flags & 1)
        rows.extend([
            ("输出包组帧/CRC", t.output_pack_us if detailed_output else None, previous),
            ("同步→串口启动（累计，不参与相加）", t.output_start_us if detailed_output else None, previous),
            ("输出包串口启动→TC完成", t.output_tx_us if detailed_output else None, previous),
            ("同步→串口完成（累计，不参与相加）", t.output_us if t.output_flags & 1 else None, previous),
            ("PC完整帧解码", int(snapshot.decode_ms*1000), scope+"，主机单调时钟"),
            ("解码→UI更新入口", int(max(0,time.perf_counter()-snapshot.decoded_mono)*1000000)
             if snapshot.decoded_mono else None, scope+"，不含实际绘制/屏幕刷新")])
        self.stage_table.setRowCount(len(rows))
        for row, (label, value, scope) in enumerate(rows):
            for col, text in enumerate((label,self._ms(value),scope)):
                self.stage_table.setItem(row,col,QTableWidgetItem(text))


class SerialReceiver(threading.Thread):
    def __init__(self, port: str, baud: int):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.running = True
        self.lock = threading.Lock()
        self.buffer = bytearray()
        self.latest: Optional[Snapshot] = None
        self.latest_fast: Optional[Snapshot] = None
        self.chunk_sequence = None
        self.chunk_total = 0
        self.chunk_data = bytearray()
        # Preserve every received product coordinate even when waveform drawing
        # is slower than serial reception. No interpolation or positioning here.
        self.output_queue = deque(maxlen=2048)
        self.last_error = ""
        self.port_opened = False
        self.opened_at = 0.0
        self.last_byte_at = 0.0
        self.last_frame_at = 0.0
        self.frames_total = 0
        self.crc_errors = 0
        self.dropped_sequences = 0
        self._last_sequence: Optional[int] = None
        self.bytes_total = 0
        self.fps = 0.0
        self.byte_rate = 0.0
        self._window_frames = 0
        self._window_bytes = 0
        self._window_time = time.perf_counter()

    def run(self) -> None:
        try:
            port = serial.Serial(self.port, self.baud, timeout=0.02,
                                 write_timeout=0.5)
        except Exception as exc:
            with self.lock:
                self.last_error = str(exc)
            return
        with self.lock:
            self.port_opened = True
            self.opened_at = time.perf_counter()
        try:
            while self.running:
                with self.lock:
                    pending = bytes(getattr(self, "_pending_write", b""))
                    if pending:
                        self._pending_write.clear()
                if pending:
                    port.write(pending)
                count = port.in_waiting
                chunk = port.read(count if count > 0 else 1)
                if not chunk:
                    with self.lock:
                        self._update_rates_locked()
                    continue
                with self.lock:
                    self.last_byte_at = time.perf_counter()
                    self.buffer.extend(chunk)
                    self.bytes_total += len(chunk)
                    self._window_bytes += len(chunk)
                    self._parse_locked()
                    self._update_rates_locked()
        except Exception as exc:
            with self.lock:
                self.last_error = str(exc)
        finally:
            try:
                port.close()
            finally:
                with self.lock:
                    self.port_opened = False

    def _update_rates_locked(self) -> None:
        now = time.perf_counter()
        elapsed = now - self._window_time
        if elapsed >= 1.0:
            self.fps = self._window_frames / elapsed
            self.byte_rate = self._window_bytes / elapsed
            self._window_frames = 0
            self._window_bytes = 0
            self._window_time = now

    def _accept_locked(self, snapshot: Snapshot) -> None:
        fast = snapshot.fast_position
        if fast or (self.latest_fast is None and snapshot.flags & (FLAG_BEFORE | FLAG_PROCESSED)):
            if self._last_sequence is not None:
                delta = (snapshot.sequence - self._last_sequence) & 0xFFFFFFFF
                if 1 < delta < 0x80000000:
                    self.dropped_sequences += delta - 1
            self._last_sequence = snapshot.sequence
        if fast:
            self.latest_fast = snapshot
        else:
            self.latest = snapshot
        # Diagnostics are slower snapshots. Never append their old coordinates
        # after a newer fast output, nor count intentional diagnostic decimation as loss.
        if fast or self.latest_fast is None:
            self.output_queue.append((snapshot.received_at, snapshot.sequence,
                                      snapshot.tick_ms, snapshot.position))
            self._window_frames += 1
        self.last_frame_at = time.perf_counter()
        self.frames_total += 1

    def position_snapshot(self):
        with self.lock:
            return self.latest_fast

    def _accept_chunk_locked(self, frame):
        count = frame[3]
        if (frame[2] != 1 or count > CHUNK_MAX_BYTES or frame[-2:] != FOOTER or
                crc16_ccitt(frame[2:-4]) != struct.unpack_from("<H", frame, len(frame)-4)[0]):
            raise ValueError("diagnostic chunk CRC/version")
        seq, offset, total = struct.unpack_from("<IHH", frame, 4)
        if not count or not (DIAG_FIXED_HEADER+4 <= total <= MAX_DIAG_FRAME) or offset+count > total:
            raise ValueError("diagnostic chunk bounds")
        if offset == 0:
            self.chunk_sequence, self.chunk_total = seq, total
            self.chunk_data.clear()
        if seq != self.chunk_sequence or total != self.chunk_total or offset != len(self.chunk_data):
            self.chunk_data.clear()
            self.chunk_sequence = None
            raise ValueError("diagnostic chunk ordering")
        self.chunk_data.extend(frame[12:-4])
        if len(self.chunk_data) == total:
            snapshot = decode_diagnostic(bytes(self.chunk_data))
            self.chunk_data.clear()
            self.chunk_sequence = None
            if snapshot.sequence != seq:
                raise ValueError("diagnostic chunk sequence")
            self._accept_locked(snapshot)

    def _parse_locked(self) -> None:
        while len(self.buffer) >= 2:
            diag_i = self.buffer.find(DIAG_HEADER)
            pos_i = self.buffer.find(LEGACY_HEADER)
            fast_i = self.buffer.find(FAST_HEADER)
            chunk_i = self.buffer.find(CHUNK_HEADER)
            candidates = [i for i in (diag_i, pos_i, fast_i, chunk_i) if i >= 0]
            if not candidates:
                if len(self.buffer) > 1:
                    del self.buffer[:-1]
                return
            start = min(candidates)
            if start:
                del self.buffer[:start]

            if self.buffer.startswith(FAST_HEADER) or self.buffer.startswith(CHUNK_HEADER):
                if len(self.buffer) < 4:
                    return
                fast = self.buffer.startswith(FAST_HEADER)
                frame_len = FAST_FRAME_LEN if fast else 16 + self.buffer[3]
                if ((fast and self.buffer[2:4] != bytes((1, 30))) or
                        (not fast and (self.buffer[2] != 1 or not 1 <= self.buffer[3] <= CHUNK_MAX_BYTES))):
                    del self.buffer[0]
                    self.crc_errors += 1
                    continue
                if len(self.buffer) < frame_len:
                    return
                packet = bytes(self.buffer[:frame_len])
                try:
                    if fast:
                        self._accept_locked(decode_fast_position(packet))
                    else:
                        self._accept_chunk_locked(packet)
                except ValueError:
                    del self.buffer[0]
                    self.crc_errors += 1
                    continue
                del self.buffer[:frame_len]
                continue

            if self.buffer.startswith(DIAG_HEADER):
                if len(self.buffer) < 6:
                    return
                payload_len = struct.unpack_from("<H", self.buffer, 4)[0]
                frame_len = DIAG_FIXED_HEADER + payload_len + 4
                if frame_len < DIAG_FIXED_HEADER + 4 or frame_len > MAX_DIAG_FRAME:
                    del self.buffer[0]
                    self.crc_errors += 1
                    continue
                if len(self.buffer) < frame_len:
                    return
                frame = bytes(self.buffer[:frame_len])
                try:
                    snapshot = decode_diagnostic(frame)
                except ValueError:
                    del self.buffer[0]
                    self.crc_errors += 1
                    continue
                del self.buffer[:frame_len]
                self._accept_locked(snapshot)
                continue

            if len(self.buffer) < POS_FRAME_LEN:
                return
            frame = bytes(self.buffer[:POS_FRAME_LEN])
            try:
                snapshot = decode_position(frame)
            except ValueError:
                del self.buffer[0]
                self.crc_errors += 1
                continue
            del self.buffer[:POS_FRAME_LEN]
            self._accept_locked(snapshot)

    def take_output_points(self):
        with self.lock:
            points = list(self.output_queue)
            self.output_queue.clear()
            return points

    def snapshot(self):
        with self.lock:
            now = time.perf_counter()
            wait_seconds = (now - self.opened_at
                            if self.port_opened and self.opened_at else 0.0)
            silence_seconds = (now - (self.last_byte_at or self.opened_at)
                               if self.port_opened and self.opened_at else 0.0)
            frame_silence_seconds = (now - (self.last_frame_at or self.opened_at)
                                     if self.port_opened and self.opened_at else 0.0)
            return (self.latest, self.fps, self.byte_rate, self.frames_total,
                    self.crc_errors, self.dropped_sequences,
                    self.bytes_total, self.last_error,
                    self.port_opened, wait_seconds, silence_seconds,
                    frame_silence_seconds)

    def stop(self) -> None:
        self.running = False
        # A new receiver must not race the old thread for the COM handle.
        # Read and write operations above both have finite timeouts.
        if self.is_alive() and threading.current_thread() is not self:
            self.join(timeout=1.0)

    def send(self, data: bytes) -> None:
        # Kept on the receiver object so reads and writes use one serial owner.
        with self.lock:
            self._pending_write = getattr(self, "_pending_write", bytearray())
            self._pending_write.extend(data)


def observation_values(snapshot: Snapshot):
    o = snapshot.observation
    if o is None or not o.status & 1 or not o.complete:
        return None
    edge = EDGE_ORDER[o.edge]
    prefix = sum(SEG_BOARDS[edge][:o.segment])
    indices = np.arange(o.count, dtype=int) + prefix
    if o.status & 4:
        indices = EDGE_SENSORS[edge] - 1 - indices
    measured = np.array([bool(o.mask & (1 << i)) for i in range(o.count)])
    master = snapshot.processed.get(edge)
    if master is None or master.size != EDGE_SENSORS[edge]:
        return None
    return edge, indices, measured, o.before, o.after, master[indices]


class WaveformPanel(QWidget):
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        controls = QHBoxLayout()
        self.latest = None
        self.layer_box = QComboBox()
        self.layer_box.addItem("处理后波形＋固件质心", "centroid")
        self.layer_box.addItem("处理后波形（不带标记）", "processed")
        self.layer_box.addItem("原始采集幅值（选定板・解调后）", "before")
        self.layer_box.addItem("板端处理后（选定板）", "board")
        self.auto_range = QCheckBox("Y轴自动范围")
        self.auto_range.setChecked(True)
        self.log_scale = QCheckBox("Y轴对数显示")
        self.pause = QCheckBox("暂停画面")
        for widget in (self.layer_box, self.auto_range, self.log_scale, self.pause):
            controls.addWidget(widget)
        controls.addStretch(1)
        layout.addLayout(controls)
        self.layer_note = QLabel("处理后＝板端处理＋主控选峰；红虚线＝时域滤波后的固件质心；黄点/星形＝候选调试")
        self.layer_note.setWordWrap(True)
        layout.addWidget(self.layer_note)
        self.layer_box.currentIndexChanged.connect(self._refresh_layer)
        self.pause.toggled.connect(lambda paused: self._refresh_layer() if not paused else None)

        self.canvas = pg.GraphicsLayoutWidget()
        self.canvas.setBackground("#101418")
        layout.addWidget(self.canvas, 1)
        self.plots = {}
        self.processed_curves = {}
        self.centroid_lines = {}
        self.segment_lines = {}
        for index, edge in enumerate(EDGE_ORDER):
            row, col = divmod(index, 2)
            plot = self.canvas.addPlot(row=row, col=col, title=EDGE_LABELS[edge])
            plot.showGrid(x=True, y=True, alpha=0.18)
            plot.setLabel("left", "幅值")
            plot.setLabel("bottom", "传感器索引")
            processed_curve = plot.plot(pen=pg.mkPen("#ffb74d", width=1.8), name="处理后")
            candidate_curve = plot.plot([], [], pen=None, symbol="o", symbolSize=8,
                                        symbolBrush="#ffee58", name="固件候选")
            selected_curve = plot.plot([], [], pen=None, symbol="star", symbolSize=13,
                                       symbolBrush="#ef5350", name="固件选中")
            centroid_line = pg.InfiniteLine(angle=90, pen=pg.mkPen("#ef5350", width=1.5, style=Qt.DashLine))
            centroid_line.hide()
            plot.addItem(centroid_line)
            segment_lines = []
            offset = 0
            for segment in SEG_BOARDS[edge][:-1]:
                offset += segment
                segment_line = pg.InfiniteLine(
                    float(offset),
                    angle=90, pen=pg.mkPen("#546e7a", style=Qt.DotLine))
                plot.addItem(segment_line)
                segment_lines.append((offset, segment_line))
            self.plots[edge] = plot
            self.processed_curves[edge] = processed_curve
            if not hasattr(self, "candidate_curves"):
                self.candidate_curves, self.selected_curves = {}, {}
            self.candidate_curves[edge] = candidate_curve
            self.selected_curves[edge] = selected_curve
            self.centroid_lines[edge] = centroid_line
            self.segment_lines[edge] = segment_lines

    def _refresh_layer(self):
        if self.latest is not None:
            self.update_snapshot(self.latest)

    @staticmethod
    def _axis_limits(edge: str, params: Optional[RuntimeValues]) -> tuple[float, float]:
        if params and len(params.edge_min) == len(EDGE_ORDER):
            i = EDGE_ORDER.index(edge)
            return params.edge_min[i], params.edge_max[i]
        fixed = {
            "up": (-OUTER_OFFSET, SCREEN_W + OUTER_OFFSET),
            "down": (-OUTER_OFFSET, SCREEN_W + OUTER_OFFSET),
            "left": (-OUTER_OFFSET, SCREEN_H + OUTER_OFFSET),
            "right": (SCREEN_H + OUTER_OFFSET, -OUTER_OFFSET),
            "in_up": (0.0, SCREEN_W), "in_down": (0.0, SCREEN_W),
            "in_left": (0.0, SCREEN_H), "in_right": (SCREEN_H, 0.0),
        }
        return fixed[edge]

    @staticmethod
    def _default_index_to_axis(edge: str, index: float) -> float:
        """Map detector index using PCB segments, not the mechanical frame span."""
        segments = SEG_BOARDS[edge]
        total_len = sum(PCB_NOMINAL_MM[n] for n in segments)
        prefix_idx = 0.0
        before_len = 0.0
        seg_board = segments[-1]
        for board in segments:
            n = float(board)
            if index < prefix_idx + n:
                seg_board = board
                break
            prefix_idx += n
            before_len += PCB_NOMINAL_MM[board]
        center = SCREEN_W * 0.5 if edge in ("up", "down", "in_up", "in_down") else SCREEN_H * 0.5
        value = (center - total_len * 0.5 + before_len +
                 PCB_FIRST_DETECTOR_MM[seg_board] +
                 (index - prefix_idx) * DETECTOR_PITCH_MM)
        return 2.0 * center - value if edge in ("right", "in_right") else value

    @classmethod
    def _map_axis(cls, edge: str, index: float,
                  params: Optional[RuntimeValues]) -> float:
        if params and len(params.edge_min) == len(EDGE_ORDER):
            i = EDGE_ORDER.index(edge)
            # Firmware applies calibration atomically.  A partial validation
            # mask is diagnostic only; mixing calibrated and default edges
            # would manufacture a false inner/outer centroid displacement.
            if params.calibration_valid_mask == 0xFF:
                raw = params.calibration_raw[i]
                mm = params.calibration_mm[i]
                if len(raw) >= 2 and len(raw) == len(mm):
                    if index <= raw[0]: a, b = 0, 1
                    elif index >= raw[-1]: a, b = len(raw) - 2, len(raw) - 1
                    else:
                        b = next(j for j, v in enumerate(raw) if index <= v)
                        a = b - 1
                    dr = raw[b] - raw[a]
                    if abs(dr) > 1e-6:
                        return mm[a] + (index - raw[a]) * (mm[b] - mm[a]) / dr
            # Firmware diagnostic ranges describe the default map endpoints;
            # use the same piecewise geometry instead of stretching to frame size.
            return cls._default_index_to_axis(edge, index)
        return cls._default_index_to_axis(edge, index)

    @classmethod
    def _index_to_axis(cls, edge: str, index: float, count: int,
                       params: Optional[RuntimeValues]) -> float:
        return cls._map_axis(edge, index, params)

    @classmethod
    def _wave_axis(cls, edge: str, count: int,
                   params: Optional[RuntimeValues]) -> np.ndarray:
        # A waveform is sampled on detector channels, so its only lossless
        # horizontal coordinate is the sensor index.  Physical millimetres are
        # firmware results and are shown in the overview, not reconstructed by
        # UI from obsolete per-edge calibration nodes.
        return np.arange(count, dtype=float)

    def update_snapshot(self, snapshot: Snapshot) -> None:
        if self.pause.isChecked():
            return
        self.latest = snapshot
        layer = self.layer_box.currentData()
        observation = observation_values(snapshot)
        if layer in ("before", "board"):
            self.layer_note.setText("按板诊断需在“信号链路・分层诊断”中开启；未采样处留空。原始层是解调幅值，非ADC时域数据；不与其他轮次拼接。")
        else:
            self.layer_note.setText("处理后＝板端处理＋主控选峰；红虚线＝时域滤波后的固件质心；黄点/星形＝候选调试。后台快照不代表每次报点。")
        for edge in EDGE_ORDER:
            processed = snapshot.processed.get(edge)
            wave_axis = np.arange(processed.size) if processed is not None else np.array([])
            if layer in ("before", "board"):
                processed = None
                if observation is not None and observation[0] == edge:
                    _, wave_axis, measured, before, after, _ = observation
                    processed = np.where(measured, before if layer == "before" else after, np.nan)
            edge_index = EDGE_ORDER.index(edge)
            seen = bool(snapshot.edge_seen_mask & (1 << edge_index))
            centroid = snapshot.centroids.get(edge)
            centroid_valid = bool(centroid and centroid.valid and
                                  math.isfinite(centroid.position))
            if not seen:
                state, state_color = "通信未收到", "#ef5350"
            elif centroid_valid:
                state, state_color = "通信正常・质心有效", "#81c784"
            else:
                state, state_color = "通信正常・未输出有效质心", "#ffb74d"
            if layer in ("before", "board"):
                state = "选定板本轮采样" if processed is not None else "本轮未提供此层"
                state_color = "#80cbc4" if processed is not None else "#90a4ae"
            self.plots[edge].setTitle(
                f"{EDGE_LABELS[edge]}　<span style='color:{state_color}'>{state}</span>")
            if processed is not None:
                self.processed_curves[edge].setData(wave_axis, processed, connect="finite")
                self.processed_curves[edge].show()

                # Infinite centroid/segment lines can dominate pyqtgraph's
                # automatic bounds and collapse the X axis to a single
                # detector position.  The waveform itself is the authoritative
                # display extent, so keep its complete sensor span visible.
                finite_axis = wave_axis[np.isfinite(wave_axis)]
                if finite_axis.size >= 2:
                    x_min = float(np.min(finite_axis))
                    x_max = float(np.max(finite_axis))
                    if x_max > x_min:
                        self.plots[edge].setXRange(x_min, x_max, padding=0.02)

                # This is view scaling only: the uint16 samples received from
                # firmware are passed to the curve unchanged.
                if self.auto_range.isChecked() and processed.size:
                    y_max = max(1.0, float(np.nanmax(processed))) if np.isfinite(processed).any() else 1.0
                    self.plots[edge].setYRange(0.0, y_max * 1.08, padding=0.0)
            else:
                self.processed_curves[edge].setData([], [])
                self.processed_curves[edge].hide()
            if centroid_valid and layer == "centroid":
                self.centroid_lines[edge].setPos(centroid.position)
                self.centroid_lines[edge].show()
            else:
                self.centroid_lines[edge].hide()
            candidates = snapshot.candidates.get(edge, ())
            self.candidate_curves[edge].setData(
                [c.position for c in candidates],
                [c.peak * 4095.0 for c in candidates]
            )
            selected = snapshot.selection.selected[EDGE_ORDER.index(edge)] if snapshot.selection else 0xFF
            if selected < len(candidates):
                c = candidates[selected]
                self.selected_curves[edge].setData(
                    [c.position],
                    [c.peak * 4095.0])
            else:
                self.selected_curves[edge].setData([], [])
            self.candidate_curves[edge].setVisible(layer == "centroid")
            self.selected_curves[edge].setVisible(layer == "centroid")
            for offset, line in self.segment_lines[edge]:
                line.setPos(float(offset))
            if not self.auto_range.isChecked():
                self.plots[edge].enableAutoRange(axis="y", enable=False)
            self.plots[edge].setLogMode(y=self.log_scale.isChecked())


class StableRangeDisplay:
    """Debounce the range overlay without modifying waveform/product data."""
    ON_FRAMES = 4
    ON_SECONDS = 0.20
    OFF_FRAMES = 2
    OFF_SECONDS = 0.08
    STALE_SECONDS = 0.35

    def __init__(self):
        self.clear()

    def clear(self):
        self.states = {}
        self.frame_key = None
        self.tick = None
        self.observed_at = None

    def update(self, snapshot, now=None):
        now = time.perf_counter() if now is None else now
        key = (snapshot.sequence, snapshot.tick_ms)
        if key == self.frame_key:
            return  # Redrawing/toggling one frame is not another observation.
        if (self.observed_at is not None and now - self.observed_at > self.STALE_SECONDS or
                self.tick is not None and (snapshot.tick_ms < self.tick or
                                           snapshot.tick_ms - self.tick > 350)):
            self.clear()
        self.frame_key, self.tick = key, snapshot.tick_ms
        self.observed_at = now
        for e, edge in enumerate(EDGE_ORDER):
            values = snapshot.processed.get(edge)
            if (not snapshot.edge_seen_mask & (1 << e) or values is None or
                    len(values) != EDGE_SENSORS[edge]):
                self.states.pop(edge, None)
                continue
            lit = np.asarray(values) > 0
            state = self.states.get(edge)
            if state is None:
                n = len(lit)
                state = dict(hits=np.zeros(n, dtype=np.int32),
                             misses=np.zeros(n, dtype=np.int32),
                             on_since=np.full(n, now), off_since=np.full(n, now),
                             active=np.zeros(n, dtype=bool))
                self.states[edge] = state
            hits, misses = state['hits'], state['misses']
            state['on_since'][lit & (hits == 0)] = now
            state['off_since'][~lit & (misses == 0)] = now
            hits[:] = np.where(lit, np.minimum(hits + 1, self.ON_FRAMES), 0)
            misses[:] = np.where(~lit, np.minimum(misses + 1, self.OFF_FRAMES), 0)
            state['active'] |= ((hits >= self.ON_FRAMES) &
                                (now - state['on_since'] >= self.ON_SECONDS))
            state['active'] &= ~((misses >= self.OFF_FRAMES) &
                                 (now - state['off_since'] >= self.OFF_SECONDS))

    def mask(self, edge):
        state = self.states.get(edge)
        if state is None:
            return None
        active = state['active']
        # A single stable diode is not enough to draw a beam-width boundary.
        neighbour = np.zeros(len(active), dtype=bool)
        neighbour[1:] |= active[:-1]
        neighbour[:-1] |= active[1:]
        return active & neighbour


class OverviewPanel(QWidget):
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)
        self.canvas = TimedPlotWidget()
        self.canvas.setBackground("#101418")
        self.canvas.setAspectLocked(True)
        self.canvas.setMouseEnabled(x=True, y=True)
        self.canvas.showGrid(x=True, y=True, alpha=0.15)
        self.canvas.setLabel("bottom", "X（内屏有效区左下角 = 0）", units="mm")
        self.canvas.setLabel("left", "Y（内屏有效区左下角 = 0）", units="mm")

        # The inner rectangle is the active screen.  The outer detector frame
        # is expanded by 25 mm on all four sides.  This is display geometry
        # only; all point positions still come directly from firmware.
        assembly = QGraphicsRectItem(QRectF(-OUTER_OFFSET, -OUTER_OFFSET,
                                            ASSEMBLY_W, ASSEMBLY_H))
        assembly.setPen(pg.mkPen("#78909c", width=2))
        assembly.setBrush(pg.mkBrush(0, 0, 0, 0))
        assembly.setZValue(-20)
        self.canvas.addItem(assembly)
        active = QGraphicsRectItem(QRectF(0.0, 0.0, SCREEN_W, SCREEN_H))
        active.setPen(pg.mkPen("#b0bec5", width=2))
        active.setBrush(pg.mkBrush(15, 74, 62, 70))
        active.setZValue(-15)
        self.canvas.addItem(active)

        # Make the test-bench zero unambiguous even though the complete outer
        # frame (and possible off-screen intersections) uses negative axes.
        origin_x = pg.InfiniteLine(pos=0.0, angle=90, movable=False,
                                   pen=pg.mkPen("#ffca28", width=1, style=Qt.DashLine))
        origin_y = pg.InfiniteLine(pos=0.0, angle=0, movable=False,
                                   pen=pg.mkPen("#ffca28", width=1, style=Qt.DashLine))
        origin_x.setZValue(-10)
        origin_y.setZValue(-10)
        self.canvas.addItem(origin_x)
        self.canvas.addItem(origin_y)
        self.origin_dot = self.canvas.plot([0.0], [0.0], pen=None, symbol="+",
                                           symbolSize=15,
                                           symbolPen=pg.mkPen("#ffee58", width=3))
        self.origin_label = pg.TextItem("内屏有效区左下角  (0, 0)",
                                        color="#ffee58", anchor=(0.0, 1.0))
        self.origin_label.setPos(5.0, -3.0)
        self.origin_label.setZValue(20)
        self.canvas.addItem(self.origin_label)
        # Firmware reports four candidate slots in fixed order:
        # top, bottom, left, right.  line_valid_mask marks the two lines that
        # were actually selected for the current crossing.
        self.lines = {}
        self.pair_segments = {}
        for side, color in enumerate(("#29b6f6", "#26c6da", "#ab47bc", "#5c6bc0")):
            line = pg.InfiniteLine(angle=0, movable=False,
                                   pen=pg.mkPen(color, width=2))
            line.hide()
            self.canvas.addItem(line)
            self.lines[side] = line
            segment = self.canvas.plot([], [], pen=pg.mkPen(color, width=3))
            segment.hide()
            self.pair_segments[side] = segment
        # Display-only extensions through the actual top/bottom centroid pairs.
        # These guides never participate in firmware positioning or the trail.
        self.pair_guides = {}
        self.pair_guide_endpoints = {}
        for side, color in ((0, "#40c4ff"), (1, "#ffab40")):
            guide = pg.InfiniteLine(angle=90, movable=False,
                                    pen=pg.mkPen(color, width=2, style=Qt.DashLine))
            guide.setZValue(6)
            guide.hide()
            self.canvas.addItem(guide)
            self.pair_guides[side] = guide
        self.edge_dots = {
            edge: self.canvas.plot([], [], pen=None, symbol="o", symbolSize=8,
                                   symbolBrush=EDGE_COLORS[edge],
                                   symbolPen=pg.mkPen("#eceff1", width=1))
            for edge in EDGE_ORDER
        }
        # Display-only support ranges derived from the processed waveform.
        # The endpoints are mapped to physical edge coordinates; no range
        # endpoint is used by firmware positioning or by the UI crossing.
        self.edge_ranges = {
            edge: self.canvas.plot([], [], pen=pg.mkPen(EDGE_COLORS[edge], width=6),
                                   symbol="o", symbolSize=7,
                                   symbolBrush=EDGE_COLORS[edge],
                                   symbolPen=pg.mkPen("#eceff1", width=1))
            for edge in EDGE_ORDER
        }
        for item in self.edge_ranges.values():
            item.setZValue(8)
        self.range_mode = False
        self.range_endpoints = {}
        self.range_snapshot = None
        self.range_map_key = None
        self.range_maps = {}
        self.range_display = StableRangeDisplay()
        self.range_expiry_timer = QTimer(self)
        self.range_expiry_timer.setInterval(100)
        self.range_expiry_timer.timeout.connect(self._expire_range_display)
        self.range_expiry_timer.start()
        self.range_boundary_lines = {}
        for side, edge in enumerate(("up", "down", "left", "right")):
            for endpoint in (0, 1):
                guide = pg.InfiniteLine(
                    angle=0, movable=False,
                    pen=pg.mkPen(EDGE_COLORS[edge], width=1.5, style=Qt.DashLine))
                guide.hide()
                self.canvas.addItem(guide)
                self.range_boundary_lines[side, endpoint] = guide
        self.firmware_dot = self.canvas.plot([], [], pen=None, symbol="o", symbolSize=13,
                                             symbolBrush="#ef5350")
        self.cross_dot = self.canvas.plot([], [], pen=None, symbol="x", symbolSize=14,
                                          symbolPen=pg.mkPen("#ffee58", width=2))
        self.cross_label = pg.TextItem("", color="#ffee58", anchor=(0.0, 1.0))
        self.cross_label.setZValue(30)
        self.cross_label.hide()
        self.canvas.addItem(self.cross_label)
        self.selection_dot = self.canvas.plot([], [], pen=None, symbol="star", symbolSize=16,
                                              symbolBrush="#26c6da")
        self.trail_curve = self.canvas.plot([], [], pen=pg.mkPen("#ff8a65", width=2), connect="finite")
        self.trail_curve.setZValue(5)
        # Only the two aggregate-line intersection is authoritative in the
        # physical view.  Hide legacy final/selection/trail markers so one
        # result cannot look like several different intersections.
        self.firmware_dot.hide()
        self.selection_dot.hide()
        self.trail = deque(maxlen=3000)
        self.trail_connected = False
        self.trail_sequence = None
        self.trail_tick = None
        self.trail_received_at = None
        layout.addWidget(self.canvas, 7)

        side = QWidget()
        side_layout = QHBoxLayout(side)
        side_layout.setContentsMargins(0, 2, 0, 0)
        side_layout.setSpacing(4)
        self.value_labels = {}
        for title, key in (("固件最终坐标", "position"),
                           ("选中两线原始交点", "line"), ("固件稳定输出", "cross")):
            box = QGroupBox(title)
            box_layout = QVBoxLayout(box)
            label = QLabel("未提供")
            label.setAlignment(Qt.AlignCenter)
            label.setStyleSheet("font-size:14px;font-weight:600")
            box_layout.addWidget(label)
            side_layout.addWidget(box, 1)
            self.value_labels[key] = label
        layout.addWidget(side, 1)

        self.cross_meta = QLabel("参与线数 -  X方向选边 -  Y方向选边 -  来源 -  置信度 -")
        self.cross_meta.setWordWrap(True)
        self.cross_meta.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.cross_meta)
        self.centroid_meta = QLabel("八边质心：尚未收到")
        self.centroid_meta.setWordWrap(True)
        self.centroid_meta.setAlignment(Qt.AlignCenter)
        self.centroid_meta.setStyleSheet("color:#b0bec5")
        layout.addWidget(self.centroid_meta)
        self.joint_meta = QLabel("固件选线：尚未收到")
        self.joint_meta.setWordWrap(True)
        self.joint_meta.setAlignment(Qt.AlignCenter)
        self.joint_meta.setStyleSheet("color:#ffca28")
        layout.addWidget(self.joint_meta)
        self.pair_deviation_meta = QLabel("同侧内外质心偏差：尚未收到")
        self.pair_deviation_meta.setWordWrap(True)
        self.pair_deviation_meta.setAlignment(Qt.AlignCenter)
        self.pair_deviation_meta.setStyleSheet("color:#ffcc80")
        layout.addWidget(self.pair_deviation_meta)
        view_row = QHBoxLayout()
        reset_view = QPushButton("复位视图")
        reset_view.clicked.connect(self._fit_mechanical_view)
        view_row.addWidget(reset_view)
        self.line_toggle = QPushButton("隐藏连线")
        self.line_toggle.setCheckable(True)
        self.line_toggle.setChecked(True)
        self.line_toggle.clicked.connect(self._toggle_lines)
        view_row.addWidget(self.line_toggle)
        self.range_toggle = QPushButton("显示光照范围")
        self.range_toggle.setCheckable(True)
        self.range_toggle.setChecked(False)
        self.range_toggle.setToolTip(
            "隐藏八边质心点，显示连续4帧且至少200ms存在的相邻通道范围。"
            "缺光连续2帧且至少80ms撤销；仅辅助显示，不改变固件定位或波形。")
        self.range_toggle.clicked.connect(self._toggle_range_mode)
        self.pair_guide_toggle = QCheckBox("上下实际质心虚线")
        self.pair_guide_toggle.setChecked(True)
        self.pair_guide_toggle.setToolTip(
            "蓝色虚线：外上—内上；橙色虚线：外下—内下。"
            "按实际质心方向延伸，仅供观察，不改变固件交点。")
        self.pair_guide_toggle.toggled.connect(self._refresh_pair_guides)
        view_row.addWidget(self.pair_guide_toggle)
        self.trail_toggle = QCheckBox("显示移动轨迹")
        self.trail_toggle.setChecked(True)
        self.trail_toggle.toggled.connect(self.trail_curve.setVisible)
        view_row.addWidget(self.trail_toggle)
        clear_trail = QPushButton("清空轨迹")
        clear_trail.clicked.connect(self.clear_trail)
        view_row.addWidget(clear_trail)
        view_row.addWidget(QLabel("拖动查看其他象限，滚轮缩放"))
        view_row.addStretch(1)
        layout.addLayout(view_row)
        range_row = QHBoxLayout()
        range_row.addWidget(self.range_toggle)
        self.range_boundary_toggle = QCheckBox("连接内外范围边界（辅助虚线）")
        self.range_boundary_toggle.setChecked(True)
        self.range_boundary_toggle.toggled.connect(self._refresh_range_boundaries)
        range_row.addWidget(self.range_boundary_toggle)
        range_row.addWidget(QLabel("稳定范围：连续4帧且≥200ms，相邻≥2通道；仅辅助显示"))
        range_row.addStretch(1)
        layout.addLayout(range_row)
        self.range_meta = QLabel("")
        self.range_meta.setWordWrap(True)
        self.range_meta.setStyleSheet("color:#b0bec5")
        self.range_meta.hide()
        layout.addWidget(self.range_meta)
        note = QLabel("质心模式：圆点＝固件质心，实线＝固件求交线，上下虚线＝实际质心连线。范围模式：粗线＝显示层确认后的稳定通道，细虚线＝内外范围边界延长线，不代表实测膜内光路；观察移动时约有0.2秒确认延迟。固件波形、交点和轨迹不变，显示确认不等于固件有效光判定。")
        note.setWordWrap(True)
        note.setAlignment(Qt.AlignCenter)
        note.setStyleSheet("color:#90a4ae")
        layout.addWidget(note)
        QTimer.singleShot(0, self._fit_mechanical_view)

    def clear_trail(self) -> None:
        self.trail.clear()
        self.trail_connected = False
        self.trail_sequence = None
        self.trail_tick = None
        self.trail_received_at = None
        self.trail_curve.setData([], [])

    def _append_output(self, received_at, sequence, tick_ms, position) -> None:
        x, y, valid = position
        valid = (valid and math.isfinite(x) and math.isfinite(y) and
                 0.0 <= x <= SCREEN_W and 0.0 <= y <= SCREEN_H)
        # Reject outside-screen product points from old firmware as well.
        # Coordinates are never clamped, filtered or interpolated in UI.
        if (self.trail_sequence is not None and
                (sequence < self.trail_sequence or tick_ms < self.trail_tick)):
            self.trail_connected = False
        if (self.trail_tick is not None and
                tick_ms - self.trail_tick > 500):
            self.trail_connected = False
        if valid:
            if not self.trail_connected and self.trail:
                self.trail.append((math.nan, math.nan))
            if self.trail_received_at != received_at:
                self.trail.append((x, y))
            self.trail_connected = True
        else:
            self.trail_connected = False
        self.trail_sequence = sequence
        self.trail_tick = tick_ms
        self.trail_received_at = received_at

    def _update_output(self, snapshot: Snapshot) -> None:
        synchronous = getattr(self, "synchronous_geometry", False)
        if synchronous and snapshot.fast_position:
            return
        if not synchronous and getattr(self, "output_is_fast", False) and not snapshot.fast_position:
            return
        token = (snapshot.received_at, snapshot.sequence, snapshot.fast_position)
        if token == getattr(self, "_display_token", None):
            return
        self._display_token = token
        entered = time.perf_counter()
        # Queued points may already include the displayed latest snapshot.
        if (self.trail_received_at is None or
                snapshot.received_at > self.trail_received_at):
            self._append_output(snapshot.received_at, snapshot.sequence,
                                snapshot.tick_ms, snapshot.position)
        x, y, valid = snapshot.position
        valid = (valid and math.isfinite(x) and math.isfinite(y) and
                 0.0 <= x <= SCREEN_W and 0.0 <= y <= SCREEN_H)
        self.value_labels["position"].setText(self._format_point(x, y, valid))
        self.value_labels["cross"].setText(self._format_point(x, y, valid))
        self.firmware_dot.setData([], [])
        if valid:
            self.cross_dot.setData([x], [y])
            self.cross_label.setText(f"交点 ({x:.2f}, {y:.2f}) mm")
            self.cross_label.setAnchor((1.0 if x > SCREEN_W - 100 else 0.0,
                                        0.0 if y > SCREEN_H - 25 else 1.0))
            self.cross_label.setPos(x, y)
            self.cross_label.show()
        else:
            self.cross_dot.setData([], [])
            self.cross_label.hide()
        self.trail_curve.setData([p[0] for p in self.trail],
                                 [p[1] for p in self.trail], connect="finite")

        if snapshot.decoded_mono:
            self.canvas.pending_timing = (snapshot, entered, time.perf_counter())
            self.canvas.viewport().update()

    def _toggle_lines(self, checked: bool) -> None:
        self.line_toggle.setText("隐藏连线" if checked else "显示连线")
        self._refresh_pair_guides()
        self._refresh_range_boundaries()
        if not checked:
            for item in self.lines.values():
                item.hide()
            for item in self.pair_segments.values():
                item.hide()

    def _toggle_range_mode(self, checked: bool) -> None:
        self.range_mode = bool(checked)
        self.range_toggle.setText("显示八边质心" if self.range_mode else "显示光照范围")
        for item in self.edge_dots.values():
            item.setVisible(not self.range_mode)
        for item in self.edge_ranges.values():
            item.setVisible(self.range_mode)
        self.range_meta.setVisible(self.range_mode)
        self._refresh_pair_guides()
        if self.range_snapshot is not None:
            self.update_snapshot(self.range_snapshot)

    def _expire_range_display(self) -> None:
        last = self.range_display.observed_at
        if last is None or time.perf_counter() - last <= self.range_display.STALE_SECONDS:
            return
        self.range_display.clear()
        self.range_endpoints.clear()
        for item in self.edge_ranges.values():
            item.setData([], [])
            item.hide()
        self._refresh_range_boundaries()
        self.range_meta.setText("稳定光照范围：数据中断，等待新的连续观测")

    def _refresh_range_boundaries(self, *_args) -> None:
        enabled = (self.range_mode and self.line_toggle.isChecked() and
                   self.range_boundary_toggle.isChecked())
        for side, (outer, inner) in enumerate((("up", "in_up"), ("down", "in_down"),
                                                ("left", "in_left"), ("right", "in_right"))):
            outer_ends = self.range_endpoints.get(outer)
            inner_ends = self.range_endpoints.get(inner)
            for endpoint in (0, 1):
                guide = self.range_boundary_lines[side, endpoint]
                if not enabled or outer_ends is None or inner_ends is None:
                    guide.hide()
                    continue
                # Both spans are ordered in physical X/Y, including reversed
                # RIGHT arrays. Endpoint correspondence is illustrative only.
                p1, p2 = outer_ends[endpoint], inner_ends[endpoint]
                guide.setPos(p1)
                guide.setAngle(math.degrees(math.atan2(p2[1] - p1[1], p2[0] - p1[0])))
                guide.show()

    @staticmethod
    def _processed_support(processed: Optional[np.ndarray]) -> Optional[tuple[int, int]]:
        """Return the first/last nonzero processed sensor index.

        The firmware already gates the support outside its accepted lobe. The
        UI only finds the displayed nonzero extent; it does not threshold,
        smooth, or reinterpret the waveform.
        """
        if processed is None:
            return None
        values = np.asarray(processed)
        if values.size == 0:
            return None
        indices = np.flatnonzero(values > 0)
        if indices.size == 0:
            return None
        return int(indices[0]), int(indices[-1])

    @staticmethod
    def _range_points(edge: str, start: float, end: float) -> tuple[tuple[float, float], tuple[float, float]]:
        if edge == "up":
            return (start, SCREEN_H + OUTER_OFFSET), (end, SCREEN_H + OUTER_OFFSET)
        if edge == "down":
            return (start, -OUTER_OFFSET), (end, -OUTER_OFFSET)
        if edge == "left":
            return (-OUTER_OFFSET, start), (-OUTER_OFFSET, end)
        if edge == "right":
            return (SCREEN_W + OUTER_OFFSET, start), (SCREEN_W + OUTER_OFFSET, end)
        if edge == "in_up":
            return (start, SCREEN_H), (end, SCREEN_H)
        if edge == "in_down":
            return (start, 0.0), (end, 0.0)
        if edge == "in_left":
            return (0.0, start), (0.0, end)
        return (SCREEN_W, start), (SCREEN_W, end)

    @staticmethod
    def _range_coordinate_maps(params: Optional[RuntimeValues]) -> dict:
        """Render detector centres using runtime_params.c's active map.

        This reproduces the firmware calibration transform for drawing only;
        measured centroids and product positions remain firmware values. The
        joint model must take priority over the old independent node curves.
        """
        nominal = WaveformPanel._default_index_to_axis
        maps = {e: np.array([nominal(e, float(i)) for i in range(EDGE_SENSORS[e])])
                for e in EDGE_ORDER}
        if (not params or params.calibration_valid_mask != 0xFF or
                len(params.calibration_raw) != len(EDGE_ORDER) or
                len(params.calibration_mm) != len(EDGE_ORDER)):
            return maps

        def interpolate(z, x, y):
            j = min(max(int(np.searchsorted(x, z, side="left")) - 1, 0), len(x) - 2)
            return y[j] + (z - x[j]) * (y[j + 1] - y[j]) / (x[j + 1] - x[j])

        nodes = {}
        for edge in EDGE_ORDER:
            e = EDGE_ORDER.index(edge)
            raw = np.asarray(params.calibration_raw[e], dtype=float)
            target = np.asarray(params.calibration_mm[e], dtype=float)
            nodes[edge] = (raw, target)
            if (len(raw) >= 2 and len(raw) == len(target) and
                    np.all(np.isfinite(raw)) and np.all(np.isfinite(target)) and
                    np.all(np.diff(raw) >= 0.05)):
                maps[edge] = np.array([interpolate(float(i), raw, target)
                                       for i in range(EDGE_SENSORS[edge])])

        for axis, edges in enumerate((("up", "down", "in_up", "in_down"),
                                      ("left", "right", "in_left", "in_right"))):
            minimum = 7 if axis == 0 else 3
            if any(len(nodes[e][0]) < minimum or
                   len(nodes[e][0]) != len(nodes[e][1]) or
                   not np.all(np.isfinite(nodes[e][0])) or
                   not np.all(np.isfinite(nodes[e][1])) for e in edges):
                continue
            q = {e: np.array([nominal(e, float(i)) for i in nodes[e][0]]) for e in edges}
            y = {e: nodes[e][1] for e in edges}
            offset = {}
            if axis == 0:
                weights = {e: np.ones(len(q[e])) for e in edges}
                valid = True
                for _ in range(5):
                    numerator = denominator = 0.0
                    for e in edges:
                        w = weights[e]
                        dq = q[e] - np.sum(w * q[e]) / np.sum(w)
                        dy = y[e] - np.sum(w * y[e]) / np.sum(w)
                        numerator += np.sum(w * dq * dy)
                        denominator += np.sum(w * dq * dq)
                    if denominator <= 1e-6:
                        valid = False
                        break
                    scale = numerator / denominator
                    if not math.isfinite(scale) or not 0.70 <= scale <= 1.30:
                        valid = False
                        break
                    for e in edges:
                        w = weights[e]
                        offset[e] = np.sum(w * (y[e] - scale * q[e])) / np.sum(w)
                        residual = np.abs(scale * q[e] + offset[e] - y[e])
                        weights[e] = np.minimum(1.0, 3.0 / np.maximum(residual, 1e-6))
                if not valid:
                    continue
            else:
                slopes = []
                for e in edges:
                    for i in range(len(q[e]) - 1):
                        for j in range(i + 1, len(q[e])):
                            dq = q[e][j] - q[e][i]
                            if abs(dq) >= 20.0:
                                s = (y[e][j] - y[e][i]) / dq
                                if math.isfinite(s) and 0.70 <= s <= 1.30:
                                    slopes.append(s)
                if not 4 <= len(slopes) <= 255:
                    continue
                scale = float(np.median(slopes))
                offset = {e: float(np.median(y[e] - scale * q[e])) for e in edges}
            targets = sorted(y[edges[0]])
            aligned = []
            for target in targets:
                values = []
                for e in edges:
                    matches = [i for i, t in enumerate(y[e]) if abs(t - target) <= 0.25]
                    if matches:
                        # Firmware selects the last node on equal distance.
                        j = min(matches, key=lambda i: (abs(y[e][i] - target), -i))
                        values.append(scale * q[e][j] + offset[e])
                if len(values) < 3:
                    break
                aligned.append(float(np.median(values)))
            if len(aligned) != len(targets) or np.any(np.diff(aligned) < 1.0):
                continue
            for e in edges:
                maps[e] = np.array([interpolate(scale * nominal(e, float(i)) + offset[e],
                                                aligned, targets)
                                     for i in range(EDGE_SENSORS[e])])
        return maps

    def _refresh_pair_guides(self, *_args) -> None:
        enabled = (not self.range_mode and self.line_toggle.isChecked() and
                   self.pair_guide_toggle.isChecked() and not getattr(self, "direct_geometry", False))
        for side, guide in self.pair_guides.items():
            endpoints = self.pair_guide_endpoints.get(side)
            if not enabled or endpoints is None:
                guide.hide()
                continue
            (x1, y1), (x2, y2) = endpoints
            if not all(v is not None and math.isfinite(v)
                       for v in (x1, y1, x2, y2)):
                guide.hide()
                continue
            guide.setPos((x1, y1))
            guide.setAngle(math.degrees(math.atan2(y2 - y1, x2 - x1)))
            guide.show()

    def _fit_mechanical_view(self) -> None:
        """Reset to the complete detector assembly; user may pan afterwards."""
        view = self.canvas.getViewBox()
        margin = 20.0
        view.setRange(
            xRange=(-OUTER_OFFSET - margin, SCREEN_W + OUTER_OFFSET + margin),
            yRange=(-OUTER_OFFSET - margin, SCREEN_H + OUTER_OFFSET + margin),
            padding=0.0, disableAutoRange=True,
        )

    @staticmethod
    def _format_point(x: float, y: float, valid: bool) -> str:
        return f"({x:.2f}, {y:.2f}) mm" if valid and math.isfinite(x) and math.isfinite(y) else "未提供/无效"

    @staticmethod
    def _along(edge: str, centroid: CentroidValue,
               params: Optional[RuntimeValues]) -> Optional[float]:
        count = EDGE_SENSORS[edge]
        if not centroid.valid or count <= 0 or not math.isfinite(centroid.position):
            return None
        return WaveformPanel._map_axis(edge, centroid.position, params)

    def update_snapshot(self, snapshot: Snapshot) -> None:
        self.range_snapshot = snapshot
        self.direct_geometry = bool(snapshot.geometry and snapshot.geometry.mode)
        self.pair_guide_toggle.setEnabled(not self.direct_geometry)
        self._update_output(snapshot)

        dbg = snapshot.debug
        if dbg:
            selected_mask = dbg.line_valid_mask & 0x0F
            vertical_point_mask = (dbg.line_valid_mask >> 4) & 0x0F
            vertical_point_count = vertical_point_mask.bit_count()
            if vertical_point_count >= 3:
                x_side = f"上下{vertical_point_count}点竖直融合"
            elif vertical_point_mask == 0x03:
                x_side = "上侧2点竖直融合"
            elif vertical_point_mask == 0x0C:
                x_side = "下侧2点竖直融合"
            else:
                x_side = "无"
            if dbg.cross_source == 3:
                y_side = "左右有效点降级"
            elif dbg.cross_source == 4:
                primary = "左" if selected_mask & 0x04 else "右"
                y_side = f"{primary}侧为主·左右4点约束"
            elif dbg.cross_source == 5:
                primary = "左" if selected_mask & 0x04 else "右"
                rejected_names = ("外左", "内左", "内右", "外右")
                rejected_idx = int(round(dbg.cross_diff))
                rejected = (rejected_names[rejected_idx]
                            if 0 <= rejected_idx < len(rejected_names) else None)
                y_side = (f"{primary}侧为主·3点稳健约束·剔除{rejected}"
                          if rejected else f"{primary}侧为主·3点约束（一路缺失）")
            elif dbg.cross_source == 6:
                primary = "左" if selected_mask & 0x04 else "右"
                y_side = f"{primary}侧为主·短基线方向限幅"
            else:
                y_side = "左" if selected_mask & 0x04 else ("右" if selected_mask & 0x08 else "无")
            self.value_labels["line"].setText(self._format_point(dbg.x_line, dbg.y_line, dbg.have_x and dbg.have_y))
            if self.direct_geometry:
                g=snapshot.geometry
                x_side=GEOMETRY_SIDES[g.v_side] if g.v_side!=255 else "无"
                y_side=GEOMETRY_SIDES[g.h_side] if g.h_side!=255 else "无"
            sources = {0: "无", 1: "当前交点", 2: "交点保持",
                       3: "横向降级交点", 4: "左右4点约束交点",
                       5: "剔除离群点后的3点交点", 6: "短基线限幅交点", 7: "处理后质心直接求交"}
            quality=(f"夹角条件值 |sinγ|={dbg.cross_conf:.3f}" if self.direct_geometry else f"置信度 {dbg.cross_conf:.3f}")
            self.cross_meta.setText(
                f"参与线数 {dbg.cross_lines}　X方向选边 {x_side}　Y方向选边 {y_side}　"
                f"来源 {sources.get(dbg.cross_source, dbg.cross_source)}　"
                f"{quality}　"
                f"选线掩码 0x{selected_mask:02X}"
            )
            if self.direct_geometry:
                self.joint_meta.setText(f"固件真实连线：{x_side} × {y_side}；{GEOMETRY_REASONS[snapshot.geometry.reason]}")
            elif dbg.cross_out_valid:
                x_desc = f"{x_side}（x=常数）"
                self.joint_meta.setText(
                    f"固件选线：{x_desc} × {y_side}横向线")
            elif dbg.cross_lines == 1:
                only_side = x_side if x_side != "无" else y_side
                missing_axis = "Y（左/右）" if x_side != "无" else "X（上/下）"
                self.joint_meta.setText(
                    f"当前仅有{only_side}光路线；缺少{missing_axis}方向，无法求交")
            else:
                self.joint_meta.setText("当前没有完整的两方向质心线，无法求交")
        else:
            self.value_labels["line"].setText("未提供")
            self.cross_meta.setText("参与线数 -　X方向选边 -　Y方向选边 -　来源 -　置信度 -")
            self.joint_meta.setText("固件选线：尚未收到")

        # Candidate-selection diagnostics are not another positioning result.
        # The overview displays only position_compute's selected two lines and
        # their firmware crossing.
        self.selection_dot.setData([], [])

        for dot in self.edge_dots.values():
            dot.setData([], [])

        point_for_edge = {
            "up": lambda v: (v, SCREEN_H + OUTER_OFFSET),
            "down": lambda v: (v, -OUTER_OFFSET),
            "left": lambda v: (-OUTER_OFFSET, v),
            "right": lambda v: (SCREEN_W + OUTER_OFFSET, v),
            "in_up": lambda v: (v, SCREEN_H),
            "in_down": lambda v: (v, 0.0),
            "in_left": lambda v: (0.0, v),
            "in_right": lambda v: (SCREEN_W, v),
        }
        # Display the exact per-edge millimetre values returned by firmware.
        # Rebuilding the old independent calibration in UI made IN_RIGHT look
        # tens of millimetres away even while firmware used a joint map.
        params = snapshot.params
        map_key = ((params.calibration_valid_mask, params.calibration_raw, params.calibration_mm)
                   if params else None)
        if not self.range_maps or map_key != self.range_map_key:
            self.range_maps = self._range_coordinate_maps(params)
            self.range_map_key = map_key
            self.range_display.clear()
        self.range_display.update(snapshot)
        self.range_endpoints.clear()
        range_text = []
        for edge in EDGE_ORDER:
            centroid = snapshot.centroids.get(edge)
            value = snapshot.mapped_mm.get(edge)
            if (centroid and centroid.valid and value is not None and math.isfinite(value)):
                px, py = point_for_edge[edge](value)
                self.edge_dots[edge].setData([px], [py])
            else:
                self.edge_dots[edge].setData([], [])
            self.edge_dots[edge].setVisible(not self.range_mode)

            # Debounce only the overlay's visibility mask. Firmware samples,
            # centroids and product validity are never written back or changed.
            processed = self.range_display.mask(edge)
            seen = bool(snapshot.edge_seen_mask & (1 << EDGE_ORDER.index(edge)))
            support = self._processed_support(processed) if seen else None
            if support is None:
                self.edge_ranges[edge].setData([], [])
                self.edge_ranges[edge].setVisible(False)
                range_text.append(f"{EDGE_LABELS[edge]}：{'无稳定范围/待确认' if seen else '未收到'}")
                continue
            start_idx, end_idx = support
            coord = self.range_maps[edge]
            if end_idx >= len(coord):
                self.edge_ranges[edge].setData([], [])
                self.edge_ranges[edge].hide()
                continue
            start_mm, end_mm = sorted((float(coord[start_idx]), float(coord[end_idx])))
            if not (math.isfinite(start_mm) and math.isfinite(end_mm)):
                self.edge_ranges[edge].setData([], [])
                self.edge_ranges[edge].setVisible(False)
                continue
            p1, p2 = self._range_points(edge, start_mm, end_mm)
            self.range_endpoints[edge] = (p1, p2)
            # Keep disjoint nonzero runs separate. Never draw a lit segment
            # across zero channels between separate retained lobes.
            indices = np.flatnonzero(np.asarray(processed) > 0)
            runs = np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1)
            xs, ys = [], []
            for run in runs:
                a, b = self._range_points(edge, float(coord[run[0]]), float(coord[run[-1]]))
                xs.extend((a[0], b[0], math.nan))
                ys.extend((a[1], b[1], math.nan))
            self.edge_ranges[edge].setData(xs, ys, connect="finite")
            self.edge_ranges[edge].setVisible(self.range_mode)
            suffix = f"，{len(runs)}段" if len(runs) > 1 else ""
            range_text.append(f"{EDGE_LABELS[edge]}：索引{start_idx}–{end_idx} → "
                              f"{start_mm:.1f}–{end_mm:.1f}mm{suffix}")
        self.range_meta.setText("稳定光照范围（仅显示确认，探测器中心位置）：" + "　".join(range_text))
        self._refresh_range_boundaries()

        centroid_text = []
        for edge in EDGE_ORDER:
            centroid = snapshot.centroids.get(edge)
            value = snapshot.mapped_mm.get(edge) if centroid and centroid.valid else None
            centroid_text.append(
                (f"{EDGE_LABELS[edge]} {value:.2f}mm / idx {centroid.position:.3f}"
                 if value is not None and math.isfinite(value) else
                f"{EDGE_LABELS[edge]} 无效"
                )
            )
        self.centroid_meta.setText("固件八边实际质心（毫米 / 质心索引）：" + "　".join(centroid_text))

        # In a perpendicular cross optical path, the inner/outer members of
        # the same side must report the same along-edge physical coordinate.
        # This is deliberately a display-only diagnostic: it does not alter
        # firmware centroids, calibration maps, fitted lines, or the crossing.
        mapped = {}
        for edge in EDGE_ORDER:
            centroid = snapshot.centroids.get(edge)
            value = snapshot.mapped_mm.get(edge) if centroid and centroid.valid else None
            if value is not None and math.isfinite(value):
                mapped[edge] = value
        pair_defs = (
            ("上", "up", "in_up"),
            ("下", "down", "in_down"),
            ("左", "left", "in_left"),
            ("右", "right", "in_right"),
        )
        pair_text = []
        pair_abs = []
        for label, outer, inner in pair_defs:
            if outer in mapped and inner in mapped:
                delta = mapped[outer] - mapped[inner]
                pair_abs.append(abs(delta))
                pair_text.append(f"{label} Δ={delta:+.2f}mm")
            else:
                pair_text.append(f"{label} Δ=无效")
        x_values = [mapped[e] for e in ("up", "down", "in_up", "in_down") if e in mapped]
        y_values = [mapped[e] for e in ("left", "right", "in_left", "in_right") if e in mapped]
        axis_spreads = []
        if len(x_values) >= 2:
            x_spread = max(x_values) - min(x_values)
            axis_spreads.append(x_spread)
            pair_text.append(f"X四边离散={x_spread:.2f}mm")
        if len(y_values) >= 2:
            y_spread = max(y_values) - min(y_values)
            axis_spreads.append(y_spread)
            pair_text.append(f"Y四边离散={y_spread:.2f}mm")
        if pair_abs or axis_spreads:
            if pair_abs:
                pair_text.append(f"最大|Δ|={max(pair_abs):.2f}mm")
            max_delta = max(pair_abs + axis_spreads)
            color = "#a5d6a7" if max_delta <= 1.0 else ("#ffcc80" if max_delta <= 2.0 else "#ef9a9a")
            self.pair_deviation_meta.setStyleSheet(f"color:{color}")
        mapping_mode = "固件回传的各边映射坐标"
        self.pair_deviation_meta.setText(
            f"固件选线前质心偏差（外−内，{mapping_mode}）：" + "　".join(pair_text)
        )

        pair_endpoints = {
            0: ((mapped.get("up"), SCREEN_H + OUTER_OFFSET),
                (mapped.get("in_up"), SCREEN_H)),
            1: ((mapped.get("down"), -OUTER_OFFSET),
                (mapped.get("in_down"), 0.0)),
            2: ((-OUTER_OFFSET, mapped.get("left")),
                (0.0, mapped.get("in_left"))),
            3: ((SCREEN_W + OUTER_OFFSET, mapped.get("right")),
                (SCREEN_W, mapped.get("in_right"))),
        }
        self.pair_guide_endpoints = {side: pair_endpoints[side] for side in (0, 1)}
        self._refresh_pair_guides()

        # With a valid crossing, extend both transmitted firmware lines so the
        # intersection remains easy to inspect.  With only one direction,
        # display just the actual 25 mm inner/outer centroid segment; an
        # infinite single line could be mistaken for a valid 2-D solution.
        for side in range(4):
            if (not self.range_mode and self.line_toggle.isChecked() and dbg and side < len(dbg.lines)
                    and (dbg.line_valid_mask & (1 << side))):
                x1, y1, x2, y2 = dbg.lines[side]
                dx, dy = x2 - x1, y2 - y1
                if ((dbg.cross_out_valid or (self.direct_geometry and dbg.cross_lines==2)) and math.isfinite(dx) and
                        math.isfinite(dy) and math.hypot(dx, dy) > 1e-6):
                    self.lines[side].setPos((x1, y1))
                    self.lines[side].setAngle(math.degrees(math.atan2(dy, dx)))
                    self.lines[side].show()
                    self.pair_segments[side].hide()
                else:
                    self.lines[side].hide()
                    if self.direct_geometry or (side == 0 and vertical_point_count >= 3):
                        p1, p2 = (x1, y1), (x2, y2)
                    else:
                        p1, p2 = pair_endpoints[side]
                    if all(v is not None and math.isfinite(v)
                           for v in (*p1, *p2)):
                        self.pair_segments[side].setData(
                            [p1[0], p2[0]], [p1[1], p2[1]])
                        self.pair_segments[side].show()
                    else:
                        self.pair_segments[side].hide()
            else:
                self.lines[side].hide()
                self.pair_segments[side].hide()


class DiagnosticsPanel(QWidget):
    HEADERS = ("传感器索引", "主控处理后")

    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        controls = QHBoxLayout()
        controls.addWidget(QLabel("查看边"))
        self.edge_box = QComboBox()
        for edge in EDGE_ORDER:
            self.edge_box.addItem(EDGE_LABELS[edge], edge)
        controls.addWidget(self.edge_box)
        self.firmware_result = QLabel("固件质心 -　峰值 -　有效 -")
        controls.addWidget(self.firmware_result, 1)
        layout.addLayout(controls)
        note = QLabel("逐点原样显示主控处理后的 uint16；前两层请到“信号链路・分层诊断”按板对照。UI不做信号滤波或选峰。")
        note.setStyleSheet("color:#90a4ae")
        layout.addWidget(note)
        self.table = QTableWidget(0, len(self.HEADERS))
        self.table.setHorizontalHeaderLabels(self.HEADERS)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        layout.addWidget(self.table, 1)
        self.latest: Optional[Snapshot] = None
        self.edge_box.currentIndexChanged.connect(self._render)

    def update_snapshot(self, snapshot: Snapshot) -> None:
        self.latest = snapshot
        self._render()

    def _render(self) -> None:
        if self.latest is None:
            return
        edge = self.edge_box.currentData()
        processed = self.latest.processed.get(edge)
        count = processed.size if processed is not None else 0
        self.table.setRowCount(count)
        centroid = self.latest.centroids.get(edge)
        if centroid:
            self.firmware_result.setText(
                f"固件质心 {centroid.position:.3f}　峰值 {centroid.peak:.4f}　有效 {'是' if centroid.valid else '否'}"
            )
        else:
            self.firmware_result.setText("固件质心 -　峰值 -　有效 -")
        for row in range(count):
            values = (str(row),
                      str(int(processed[row])) if processed is not None and row < processed.size else "-")
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(row, col, item)


class SignalChainPanel(QWidget):
    """Firmware data provenance and same-cycle board comparison, without DSP."""
    def __init__(self, send_callback):
        super().__init__()
        self.send_callback, self.latest = send_callback, None
        layout = QVBoxLayout(self)
        flow = QLabel("探测器 → 模拟前端/TIA → MUX切换与建立 → ADC采样 → 18kHz解调 → 板端降噪/门限 → CAN分段上传 → 主控选峰 → 质心/时域稳定 → 标定映射 → 连线交点/输出稳定 → UART → UI显示")
        flow.setWordWrap(True)
        flow.setStyleSheet("background:#243441;color:#e0f2f1;padding:12px;font-weight:600")
        layout.addWidget(flow)
        note = QLabel("原始采集幅值＝逐颗二极管解调后的幅值，已含采样窗、背景/频域抑制；不是ADC原始电压。UI只解码、显示与发送参数。下方三层来自同轮采集，未采样通道留空，0表示实际采样后输出为0。")
        note.setWordWrap(True)
        layout.addWidget(note)
        controls=QHBoxLayout()
        self.enabled=QCheckBox("开启按板诊断")
        self.board_box=QComboBox()
        for e, edge in enumerate(EDGE_ORDER):
            for seg,n in enumerate(SEG_BOARDS[edge]):
                self.board_box.addItem(f"{EDGE_LABELS[edge]} / 第{seg}段 / {n}颗", (e,seg))
        self.raw_box=QCheckBox("采集幅值（滤波前）"); self.raw_box.setChecked(True)
        self.board_wave_box=QCheckBox("板端处理后"); self.board_wave_box.setChecked(True)
        self.master_box=QCheckBox("主控处理后"); self.master_box.setChecked(True)
        self.centroid_box=QCheckBox("固件质心"); self.centroid_box.setChecked(True)
        for widget in (self.enabled,self.board_box,self.raw_box,self.board_wave_box,self.master_box,self.centroid_box):
            controls.addWidget(widget)
        layout.addLayout(controls)
        self.state=QLabel("诊断关闭；可直接查看八边处理后波形。主控需新版固件；查看从板前两层时只需更新所选从板。")
        self.state.setWordWrap(True); layout.addWidget(self.state)
        body=QHBoxLayout(); layout.addLayout(body,1)
        left=QVBoxLayout(); body.addLayout(left,3)
        self.plot=pg.PlotWidget(background="#101418")
        self.plot.showGrid(x=True,y=True,alpha=.2)
        self.plot.setLabel("bottom","整边传感器索引（按段拼接后的显示顺序）")
        self.plot.setLabel("left","固件幅值 uint16")
        self.plot.addLegend()
        self.curves=[self.plot.plot(pen=pg.mkPen(c,width=2),name=n) for c,n in
                     (("#80cbc4","采集幅值・解调后"),("#42a5f5","板端处理后"),("#ffb74d","主控处理后"))]
        self.centroid_line=pg.InfiniteLine(angle=90,pen=pg.mkPen("#ef5350",style=Qt.DashLine,width=2))
        self.plot.addItem(self.centroid_line);self.centroid_line.hide()
        left.addWidget(self.plot,3)
        self.table=QTableWidget(0,5)
        self.table.setHorizontalHeaderLabels(("整边索引","本轮采样","采集幅值","板端处理后","主控处理后"))
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        left.addWidget(self.table,2)
        self.stages=QTableWidget(8,3)
        self.stages.setHorizontalHeaderLabels(("环节","当前证据","排查方向 / 含义"))
        self.stages.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.stages.verticalHeader().hide()
        self.stages.setEditTriggers(QTableWidget.NoEditTriggers)
        self.stages.setWordWrap(True)
        body.addWidget(self.stages,4)
        self.enabled.toggled.connect(self._subscription)
        self.board_box.currentIndexChanged.connect(self._subscription)
        for box in (self.raw_box,self.board_wave_box,self.master_box,self.centroid_box):
            box.toggled.connect(self._render)
        self.lease=QTimer(self);self.lease.timeout.connect(self._renew);self.lease.start(1000)
        self._render()

    def _subscription(self,*_):
        self._renew();self._render()

    def _renew(self):
        if self.enabled.isChecked():
            self.send_callback(("signal_diagnostic", *self.board_box.currentData()))
        elif self.sender() is not self.lease:
            self.send_callback(("signal_diagnostic",255,0))
        self._render()

    def update_snapshot(self,snapshot):
        self.latest=snapshot;self._render()

    def _render(self,*_):
        s=self.latest; data=observation_values(s) if s is not None else None
        e,seg=self.board_box.currentData();edge=EDGE_ORDER[e]
        o=s.observation if s is not None else None
        matching=bool(o and o.status&1 and (o.edge,o.segment)==(e,seg))
        stale=bool(s is not None and time.time()-s.received_at>1.5)
        available=bool(self.enabled.isChecked() and matching and data is not None and not stale)
        for curve in self.curves:curve.clear()
        self.centroid_line.hide();self.table.setRowCount(0)
        if not self.enabled.isChecked():
            text="诊断关闭；不增加CAN诊断传输。订阅断开后2.5秒自动失效。"
        elif s is None:
            text="等待串口快照；未使用历史数据填充。"
        elif stale:
            text="诊断快照超过1.5秒未更新；历史曲线已清空。实时坐标与诊断波形为不同数据流。"
        elif s.protocol_version<9:
            text="当前主控未提供分层诊断。处理后波形可用；需更新主控后才能查看采集/板端层。"
        elif not matching:
            text="已请求所选板，等待固件订阅确认；未用其他板数据代替。"
        elif not available:
            text="主控已请求，但所选板诊断数据未到齐；请核对该板是否为诊断新版。正常CAN上传状态见右表。"
        else:
            mode="全扫" if o.mode&4 else "搜索" if o.mode&2 else "ROI跟踪"
            text=f"同轮快照 #{s.sequence} / CAN轮次 {o.cycle}；{self.board_box.currentText()}；{mode}；实采{o.mask.bit_count()}/{o.count}颗。诊断约5Hz，会增加所选轮次通信耗时；ADC时域波形未上传。"
            _,indices,measured,before,after,master=data
            for curve,values,box in zip(self.curves,(before,after,master),(self.raw_box,self.board_wave_box,self.master_box)):
                curve.setData(indices,np.where(measured,values,np.nan),connect="finite")
                curve.setVisible(box.isChecked())
            self.plot.setXRange(float(indices.min()),float(indices.max()),padding=.02)
            centroid=s.centroids.get(edge)
            if self.centroid_box.isChecked() and centroid and centroid.valid and math.isfinite(centroid.position):
                self.centroid_line.setPos(centroid.position);self.centroid_line.show()
            self.table.setRowCount(len(indices))
            for row,index in enumerate(indices):
                values=(str(int(index)),"已采样" if measured[row] else "未采样",
                        *(str(int(v[row])) if measured[row] else "—" for v in (before,after,master)))
                for col,value in enumerate(values):self.table.setItem(row,col,QTableWidgetItem(value))
        self.state.setText(text)
        received="等待数据";sample="未提供";centroid_text="未提供";mapped="未提供";position="未提供"
        if s is not None:
            received="整边完整" if s.edge_seen_mask&(1<<e) else "整边未到齐"
            board=next((b for b in s.timing.boards if (b[0],b[1])==(e,seg)),None) if s.timing else None
            if board:received=f"所选段：{'完整' if board[3]&2 else '未完整'}；"+received
            if available:sample=f"{o.mask.bit_count()}/{o.count}通道 / {'4' if o.mode&8 else '2'}周期"
            c=s.centroids.get(edge)
            if c:centroid_text=f"有效：{'是' if c.valid else '否'}；索引 {c.position:.3f}"
            mm=s.mapped_mm.get(edge,float('nan'));mapped=f"{mm:.3f}mm" if math.isfinite(mm) else "无有效映射结果"
            position=f"有效：{'是' if s.position[2] else '否'}；({s.position[0]:.2f}, {s.position[1]:.2f})mm"
        rows=(
            ("① 模拟前端 / ADC","ADC时域未上传","采集幅值异常仅缩小范围，不能独自证明硬件故障；需暗场/有光对照和示波器。"),
            ("② 采样窗 / 解调",sample,"绿色：解调后、板端空间滤波前。未采样通道留空；不表示无光。"),
            ("③ 板端处理","同轮蓝色曲线" if available else "未提供","空间平滑、基线/噪声估计、自适应门限、ROI/搜索。绿有峰而蓝无峰：优先检查板端筛选。"),
            ("④ CAN同步 / 分段拼接",received,"缺段、错板号、板型或轮次不匹配属于通信链路问题，不能当成无光。"),
            ("⑤ 主控波形筛选","橙色：主控处理后" if s else "等待","主控基线/单峰选择/切峰确认；蓝有峰而橙无峰：优先检查主控筛选。"),
            ("⑥ 质心 / 时域稳定",centroid_text,"整边单峰四次权重质心，再做质心时域稳定；红虚线是整边最终固件质心，不是单板独立质心，不保证恰在峰顶。"),
            ("⑦ 标定 / 几何求交",mapped,"标定作用于索引到毫米坐标映射，不会重画波形。当前采集、选峰、滤波历史均由固件负责。"),
            ("⑧ 输出 / UART / UI",position,"最终交点还有输出有效性与稳定控制；此处为低频快照。完整时间分解见“采集与报点耗时”。"))
        for row,values in enumerate(rows):
            for col,value in enumerate(values):self.stages.setItem(row,col,QTableWidgetItem(value))
        self.stages.resizeRowsToContents()


class GeometryControls(QWidget):
    """Send a mode command and display firmware readback; no geometry solver."""
    def __init__(self, callback):
        super().__init__()
        self.callback=callback;self.latest=None
        layout=QVBoxLayout(self);layout.setContentsMargins(0,0,0,0)
        row=QHBoxLayout();layout.addLayout(row)
        row.addWidget(QLabel("交点方案"))
        self.mode_box=QComboBox()
        self.mode_box.addItem("新方案：处理后质心直接连线",1)
        self.mode_box.addItem("旧方案：竖直融合 / 横向约束",0)
        row.addWidget(self.mode_box)
        self.apply_button=QPushButton("下发方案")
        self.apply_button.clicked.connect(lambda: self.callback(("position_mode",self.mode_box.currentData())))
        row.addWidget(self.apply_button)
        self.sync_box=QCheckBox("同帧观察质心 / 连线 / 交点")
        self.sync_box.setChecked(True)
        self.sync_box.setToolTip("新方案默认将质心、连线、交点锁定为同一诊断帧（约5Hz）。取消勾选显示快速坐标，连线仍为低频快照，运动时可能不同帧。此选项只控制显示，不滤波。")
        row.addWidget(self.sync_box)
        self.confirm=QLabel();row.addWidget(self.confirm,1)
        self.detail=QLabel();self.detail.setWordWrap(True);layout.addWidget(self.detail)
        self.mode_box.currentIndexChanged.connect(self.render)
        self.timer=QTimer(self);self.timer.timeout.connect(self.render);self.timer.start(250)
        self.render()

    def update_snapshot(self,snapshot):
        self.latest=snapshot;self.render()

    def invalidate(self):
        self.latest=None;self.render()

    def render(self,*_):
        s=self.latest;g=s.geometry if s else None
        current=bool(s and time.time()-s.received_at<=1.5)
        self.apply_button.setEnabled(bool(g and current))
        self.sync_box.setEnabled(bool(g and g.mode))
        if not current or g is None:
            self.confirm.setText("等待v11主控方案回读" if not s or g is None else "诊断超时，方案回读已失效")
            self.detail.setText("线方向与入射角由固件计算；等待当前帧数据。")
            return
        name="新方案" if g.mode else "旧方案"
        self.confirm.setText(f"主控当前：{name}"+("（与选项一致）" if self.mode_box.currentData()==g.mode else "（选项尚未生效）"))
        if not g.mode:
            self.detail.setText("旧方案：保留原竖直融合、横向约束及交点滤波；下方入射角为独立实验结果。")
            return
        pair=lambda side: GEOMETRY_SIDES[side] if side!=255 else "缺失"
        angle=lambda a: f"{a:+.2f}°" if math.isfinite(a) else "—"
        self.detail.setText(f"固件连线：{pair(g.h_side)} α={angle(g.angles[0])}，{pair(g.v_side)} α={angle(g.angles[1])}；两线锐夹角 γ={angle(g.angles[2])}；{GEOMETRY_REASONS[g.reason]}。α相对+X轴，按内→外方向。")


class IncidencePanel(QWidget):
    SIDES = ("上内外", "下内外", "左内外", "右内外")
    PAIR_REASONS = ("有效", "本轮CAN未到齐", "无有效质心", "低于边对峰值门限", "坐标/基线无效", "模型计算无效")
    REASONS = ("模型解有效", "缺少指定左右边对(A束)", "缺少指定上下边对(B′束)", "超出物理范围：√(u²+v²)>n₀")

    def __init__(self, callback, compact_label):
        super().__init__()
        self.callback=callback;self.compact=compact_label;self.latest=None
        self.records=deque(maxlen=600);self.last_key=None
        self.store=QSettings("EightEdgeOpticalFilm","IncidenceExperiment")
        layout=QVBoxLayout(self)
        title=QLabel("入射角反推 · 局部区域实验")
        title.setStyleSheet("font-size:22px;font-weight:600;color:#1565c0")
        layout.addWidget(title)
        note=QLabel("新方案：固件用处理后的质心按当前标定坐标直接连线、求交并反推角度，UI仅显示。向右传播为水平正角，向上传播为竖直正角。A束取左右边对，B′束取上下边对；需在局部验证互补级联模型与光束分支。")
        note.setWordWrap(True);layout.addWidget(note)
        self.result_label=QLabel("等待新版主控角度数据")
        self.result_label.setWordWrap(True);self.result_label.setStyleSheet("font-size:20px;padding:12px;background:#e3f2fd;color:#102a43")
        layout.addWidget(self.result_label)
        self.state=QLabel();self.state.setWordWrap(True);layout.addWidget(self.state)
        group=QGroupBox("主控选边与角度参数（新方案选边同时用于求交；以主控回读为准）")
        grid=QGridLayout(group);layout.addWidget(group)
        self.hbox=QComboBox();self.hbox.addItems(("自动：有效且信号较强","固定左内外","固定右内外"))
        self.vbox=QComboBox();self.vbox.addItems(("自动：有效且信号较强","固定上内外","固定下内外"))
        self.mapbox=QComboBox();self.mapbox.addItems(("PCB物理映射（推荐起点）","现有定位标定映射（对照）"))
        for col,(label,box) in enumerate((("A束：左右边对",self.hbox),("B′束：上下边对",self.vbox),("坐标来源",self.mapbox))):
            grid.addWidget(QLabel(label),0,col*2);grid.addWidget(box,0,col*2+1)
        definitions=(("入射介质 n₀",1,2.5,1,4),("膜折射率 n₁",1,3,1.57,4),
                     ("锁定角 Θ (°)",1,89.9,77,2),("锁定角 Φ (°)",1,89.9,77,2),
                     ("边对最小峰值(0–1)",0,1,.0025,5),
                     ("上侧零位差 (mm)",-100,100,0,3),("下侧零位差 (mm)",-100,100,0,3),
                     ("左侧零位差 (mm)",-100,100,0,3),("右侧零位差 (mm)",-100,100,0,3))
        self.inputs=[]
        for i,(name,low,high,default,decimals) in enumerate(definitions):
            widget=QDoubleSpinBox();widget.setRange(low,high);widget.setDecimals(decimals);widget.setValue(default)
            widget.setSingleStep(.0005 if i==4 else .1)
            widget.setKeyboardTracking(False);self.inputs.append(widget)
            row,col=1+i//3,(i%3)*2;grid.addWidget(QLabel(name),row,col);grid.addWidget(widget,row,col+1)
        saved=self.store.value("draft","")
        try:
            values=json.loads(saved)
            if len(values)==12:
                for box,value in zip((self.hbox,self.vbox,self.mapbox),values[:3]):box.setCurrentIndex(max(0,min(box.count()-1,int(value))))
                for widget,value in zip(self.inputs,values[3:]):widget.setValue(float(value))
        except (ValueError,TypeError):pass
        actions=QHBoxLayout();layout.addLayout(actions)
        self.apply_button=QPushButton("下发选边 / 角度参数")
        self.apply_button.clicked.connect(self.apply)
        self.save_button=QPushButton("保存最近角度数据CSV")
        self.save_button.clicked.connect(self.save_records)
        self.confirm=QLabel("参数尚未与主控核对")
        actions.addWidget(self.apply_button);actions.addWidget(self.save_button);actions.addWidget(self.confirm,1)
        mapping_note=QLabel("新方案固定采用与质心点相同的定位标定映射，零位差固定为0，保证连线经过实际显示点。左右/上下选边与边对门限控制新方案求交；n₀、n₁、Θ、Φ只影响入射角反推。旧方案仍可独立选择角度映射与零位差。现有标定可能包含光路补偿，角度需实测验证。参数草稿保存在本机，方案与角度参数在主控重启后恢复编译默认值。")
        mapping_note.setWordWrap(True);layout.addWidget(mapping_note)
        self.table=QTableWidget(4,8)
        self.table.setHorizontalHeaderLabels(("边对 / 用途","状态","内侧坐标mm","外侧坐标mm","扣零后差mm","光路方向α°","反推分量","较弱峰值"))
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers);self.table.verticalHeader().hide()
        layout.addWidget(self.table)
        self.trend=pg.PlotWidget(background="#101418");self.trend.addLegend()
        self.trend.setLabel("left","推测角度","°");self.trend.setLabel("bottom","主控诊断序号")
        self.trend.showGrid(x=True,y=True,alpha=.2)
        self.curves=[self.trend.plot(pen=pg.mkPen(color,width=2),name=name) for name,color in
                     (("总倾角 θ","#ffb74d"),("水平角 +右","#80cbc4"),("竖直角 +上","#42a5f5"))]
        layout.addWidget(self.trend,1)
        explanation=QLabel("α均相对屏幕+X轴，按内→外传播：上接近+90°、下接近−90°、右接近0°、左接近±180°。总倾角不带正负；水平/竖直角按各自法向剖面定义。总倾角小于0.5°时方位角显示不可辨。角度随低频诊断快照更新（约5Hz），不代表定位报点频率；无效帧不沿用旧角度。")
        explanation.setWordWrap(True);layout.addWidget(explanation)
        for widget in (self.hbox,self.vbox,self.mapbox):widget.currentIndexChanged.connect(self._render)
        for widget in self.inputs:widget.valueChanged.connect(self._render)
        self.age_timer=QTimer(self);self.age_timer.timeout.connect(self._render);self.age_timer.start(250)
        self._render()

    def values(self):
        direct=bool(self.latest and self.latest.geometry and self.latest.geometry.mode)
        return (self.hbox.currentIndex(),self.vbox.currentIndex(),1 if direct else self.mapbox.currentIndex(),
                *(w.value() if i<5 or not direct else 0.0 for i,w in enumerate(self.inputs)))

    def apply(self):
        values=self.values();self.store.setValue("draft",json.dumps(values))
        self.callback(("incidence_config",values));self.confirm.setText("已请求下发，等待主控回读；以实际回读参数为准")

    def invalidate(self,message="已断开，等待新角度数据"):
        self.latest=None;self._render();self.state.setText(message)

    def update_snapshot(self,snapshot):
        self.latest=snapshot
        a=snapshot.incidence
        key=(snapshot.sequence,snapshot.tick_ms,snapshot.received_at)
        if a is not None and key!=self.last_key:
            self.last_key=key
            self.records.append((snapshot.sequence,snapshot.tick_ms,a))
            xs=[row[0] for row in self.records]
            for i,curve in enumerate(self.curves):
                curve.setData(xs,[row[2].result[2+i] if row[2].valid else float('nan') for row in self.records],connect="finite")
        self._render()

    def _render(self,*_):
        s=self.latest;a=s.incidence if s else None
        stale=s is not None and time.time()-s.received_at>1.5
        direct=bool(s and s.geometry and s.geometry.mode)
        self.mapbox.setEnabled(not direct)
        for widget in self.inputs[5:]:widget.setEnabled(not direct)
        if direct:
            self.mapbox.blockSignals(True);self.mapbox.setCurrentIndex(1);self.mapbox.blockSignals(False)
            for widget in self.inputs[5:]:
                widget.blockSignals(True);widget.setValue(0);widget.blockSignals(False)
        self.table.setHorizontalHeaderLabels(("边对 / 用途","状态","内侧坐标mm","外侧坐标mm",
                                             "外−内差mm" if direct else "扣零后差mm","光路方向α°","反推分量","较弱峰值"))
        for row in range(4):
            for col in range(8):self.table.setItem(row,col,QTableWidgetItem(self.SIDES[row] if col==0 else "—"))
        if s is None or stale or a is None:
            msg="诊断数据超过1.5秒未更新" if stale else "当前固件未提供入射角：需要新版主控" if s else "等待新版主控角度数据"
            self.result_label.setText(msg);self.compact.setText("入射角推测：—（"+msg+"）")
            self.state.setText("此处仅显示固件角度，不从UI显示线反算角度。")
            self.confirm.setText("参数尚未与主控核对");return
        values=self.values();actual=(*a.modes,*a.settings)
        same=all(abs(x-y)<max(1e-6,abs(y)*1e-6) for x,y in zip(values,actual))
        self.confirm.setText("主控回读与上方参数一致" if same else "上方是未生效草稿；下方显示主控当前结果")
        source=(self.SIDES[a.h_side] if a.h_side!=255 else "缺失")+" ＋ "+(self.SIDES[a.v_side] if a.v_side!=255 else "缺失")
        if a.valid:
            u,v,total,horizontal,vertical,azimuth=a.result
            az=f"{azimuth:+.2f}°" if a.azimuth_valid else "不可辨（接近垂直）"
            self.result_label.setText(f"推测总倾角 θ：{total:.2f}°    水平角：{horizontal:+.2f}°    竖直角：{vertical:+.2f}°    方位角 φ：{az}")
            self.compact.setText(f"入射角推测：水平 {horizontal:+.2f}°（右正） / 总倾角 {total:.2f}° · 局部实验")
        else:
            self.result_label.setText("本轮无有效角度："+self.REASONS[a.reason]);self.compact.setText("入射角推测：—（"+self.REASONS[a.reason]+"）")
        self.state.setText(f"诊断序号 {s.sequence}；使用 {source}；主控当前 n₀={a.settings[0]:.4f}，n₁={a.settings[1]:.4f}，Θ={a.settings[2]:.2f}°，Φ={a.settings[3]:.2f}°；坐标来源：{'现有定位标定' if a.modes[2] else 'PCB物理映射'}。模型解有效不等于精度已验证。")
        for side,pair in enumerate(a.pairs):
            selected=side in (a.h_side,a.v_side)
            label=self.SIDES[side]+(" · 已用" if selected else "")+(" / u" if side<2 else " / v")
            values=(label,self.PAIR_REASONS[a.pair_reasons[side]],*(f"{x:.4f}" if math.isfinite(x) else "—" for x in pair))
            for col,value in enumerate(values):self.table.setItem(side,col,QTableWidgetItem(value))

    def save_records(self):
        if not self.records:return
        path,_=QFileDialog.getSaveFileName(self,"保存入射角实验记录","incidence.csv","CSV (*.csv)")
        if not path:return
        import csv
        with open(path,"w",encoding="utf-8-sig",newline="") as stream:
            writer=csv.writer(stream)
            writer.writerow(["sequence","tick_ms","valid","azimuth_valid","reason","A_side","B_side","u0","v0","total_deg","horizontal_deg","vertical_deg","azimuth_deg","H_mode","V_mode","mapping","n0","n1","Theta","Phi","min_peak","zero_top","zero_bottom","zero_left","zero_right"]+
                            [f"{side}_{field}" for side in ("top","bottom","left","right") for field in ("reason","inner_mm","outer_mm","corrected_delta_mm","alpha_deg","component","min_peak")])
            for seq,tick,a in self.records:
                writer.writerow([seq,tick,int(a.valid),int(a.azimuth_valid),a.reason,a.h_side,a.v_side,*a.result,*a.modes,*a.settings]+
                                [value for i in range(4) for value in (a.pair_reasons[i],*a.pairs[i])])


class ParameterPanel(QWidget):
    def __init__(self, apply_callback):
        super().__init__()
        self.apply_callback = apply_callback
        self.loaded = False
        self.awaiting_confirmation = False
        self.pending_values: Optional[RuntimeValues] = None
        self.firmware_values: Optional[RuntimeValues] = None
        layout = QVBoxLayout(self)
        note = QLabel("这里修改的是固件运行参数。UI不使用这些参数计算数据；固件回传生效值后才更新状态。参数断电恢复编译默认值。")
        note.setWordWrap(True)
        note.setStyleSheet("color:#90a4ae")
        layout.addWidget(note)
        self.centroid_filter = QCheckBox("固件质心滤波")
        self.position_filter = QCheckBox("固件坐标滤波")
        layout.addWidget(self.centroid_filter)
        layout.addWidget(self.position_filter)
        self.fields = {}
        for label, key, lo, hi, step, decimals in (
            ("质心有效门限", "threshold", 0.0001, 0.5, 0.0005, 4),
            ("交点最低置信度", "confidence", 0.0, 1.0, 0.01, 2),
            ("坐标跳变门限 mm", "jump", 1.0, 500.0, 1.0, 1),
        ):
            row = QHBoxLayout()
            row.addWidget(QLabel(label))
            box = QDoubleSpinBox()
            box.setRange(lo, hi); box.setSingleStep(step); box.setDecimals(decimals)
            row.addWidget(box)
            layout.addLayout(row)
            self.fields[key] = box
        self.apply_button = QPushButton("下发到固件")
        self.apply_button.clicked.connect(self._apply)
        layout.addWidget(self.apply_button)
        self.state = QLabel("尚未收到固件参数")
        layout.addWidget(self.state)
        layout.addStretch(1)

    def _apply(self):
        values = RuntimeValues(
            self.centroid_filter.isChecked(), self.position_filter.isChecked(),
            self.fields["threshold"].value(),
            self.firmware_values.position_outlier_mm if self.firmware_values else 25.0,
            self.fields["confidence"].value(), self.fields["jump"].value())
        self.pending_values = values
        self.apply_callback(values)
        self.awaiting_confirmation = True
        self.state.setText("已发送，等待固件回传确认")

    def update_snapshot(self, snapshot: Snapshot):
        p = snapshot.params
        if p is None:
            return
        direct=bool(snapshot.geometry and snapshot.geometry.mode)
        self.position_filter.setEnabled(not direct)
        self.position_filter.setText("固件坐标滤波（新方案不使用；保留旧方案设置）" if direct else "固件坐标滤波")
        for key in ("confidence","jump"):
            self.fields[key].setEnabled(not direct)
            self.fields[key].setToolTip("仅供旧方案使用；新方案直接输出当前两线交点" if direct else "")
        self.firmware_values = p
        q = self.pending_values
        confirmed_now = bool(self.awaiting_confirmation and q and
                             p.centroid_filter == q.centroid_filter and
                             p.position_filter == q.position_filter and
                             abs(p.centroid_threshold - q.centroid_threshold) < 1e-5 and
                             abs(p.position_outlier_mm - q.position_outlier_mm) < 0.05 and
                             abs(p.cross_min_conf - q.cross_min_conf) < 1e-4 and
                             abs(p.position_jump_mm - q.position_jump_mm) < 0.05)
        if confirmed_now:
            self.state.setText(f"固件已确认：帧 {snapshot.sequence}")
            self.awaiting_confirmation = False
            self.pending_values = None
        elif self.awaiting_confirmation:
            self.state.setText(f"等待固件确认：帧 {snapshot.sequence}")
        else:
            self.state.setText(f"固件当前参数：帧 {snapshot.sequence}")
        if not self.loaded or confirmed_now:
            self.centroid_filter.setChecked(p.centroid_filter)
            self.position_filter.setChecked(p.position_filter)
            self.fields["threshold"].setValue(p.centroid_threshold)
            self.fields["confidence"].setValue(p.cross_min_conf)
            self.fields["jump"].setValue(p.position_jump_mm)
            self.loaded = True


class CalibrationPanel(QWidget):
    """Guide calibration and render firmware-owned fit results unchanged."""
    def __init__(self, command_callback):
        super().__init__()
        self.command_callback = command_callback
        self.latest_params: Optional[RuntimeValues] = None
        # Deterministic snake traversal of every planned grid point.  This is
        # a fixed test sequence, not a generated/random calibration pattern.
        self.plan = []
        for row, y in enumerate(CALIB_GRID_Y):
            xs = CALIB_GRID_X if row % 2 == 0 else tuple(reversed(CALIB_GRID_X))
            self.plan.extend((x, y) for x in xs)

        root = QHBoxLayout(self)
        controls = QWidget()
        left = QVBoxLayout(controls)
        note = QLabel(
            "标定时必须使用垂直入射的十字光。将光斑中心放在已知的内屏坐标，"
            "按照固定的7×3、共21点蛇形顺序逐点记录，不使用随机点。"
            "21点全部取自原45点：长边保留端部和PCB拼接区，短边保留底/中/顶。"
            "UI只下发真实坐标并显示固件结果；"
            "固件会先等待质心滤波稳定，再对与产品连线完全相同的滤波质心取中位数；"
            "单调检查、分段拟合和运行时映射均在固件端完成。"
            "当前1mm是上下四边/左右四边一致性的观察目标，不会因为暂时超差而隐藏融合线。"
        )
        note.setWordWrap(True)
        note.setStyleSheet("color:#cfd8dc")
        left.addWidget(note)

        target_group = QGroupBox("当前已知坐标")
        target_layout = QVBoxLayout(target_group)
        target_row = QHBoxLayout()
        self.target_x = QDoubleSpinBox(); self.target_x.setRange(0, SCREEN_W); self.target_x.setDecimals(1); self.target_x.setSuffix(" mm")
        self.target_y = QDoubleSpinBox(); self.target_y.setRange(0, SCREEN_H); self.target_y.setDecimals(1); self.target_y.setSuffix(" mm")
        self.capture_count = QSpinBox(); self.capture_count.setRange(5, 32); self.capture_count.setValue(20)
        target_row.addWidget(QLabel("X")); target_row.addWidget(self.target_x)
        target_row.addWidget(QLabel("Y")); target_row.addWidget(self.target_y)
        target_row.addWidget(QLabel("采样帧")); target_row.addWidget(self.capture_count)
        target_layout.addLayout(target_row)

        plan_row = QHBoxLayout()
        self.plan_step = QSpinBox(); self.plan_step.setRange(1, len(self.plan)); self.plan_step.setValue(1)
        self.load_step_button = QPushButton("加载推荐点")
        self.prev_button = QPushButton("上一点")
        self.next_button = QPushButton("下一点")
        plan_row.addWidget(QLabel(f"点阵图固定流程（共 {len(self.plan)} 点）"))
        plan_row.addWidget(self.plan_step)
        plan_row.addWidget(self.load_step_button)
        plan_row.addWidget(self.prev_button)
        plan_row.addWidget(self.next_button)
        target_layout.addLayout(plan_row)
        left.addWidget(target_group)

        action_row = QHBoxLayout()
        self.capture_button = QPushButton("记录当前点")
        self.apply_button = QPushButton("固件检查、拟合并应用")
        self.clear_button = QPushButton("清空全部标定")
        action_row.addWidget(self.capture_button)
        action_row.addWidget(self.apply_button)
        action_row.addWidget(self.clear_button)
        left.addLayout(action_row)
        self.state_label = QLabel("尚未收到固件标定状态")
        self.state_label.setWordWrap(True)
        left.addWidget(self.state_label)
        self.persistence_label = QLabel("板载Flash：等待固件状态；本机备份：等待检查")
        self.persistence_label.setWordWrap(True)
        self.persistence_label.setStyleSheet("color:#90caf9")
        left.addWidget(self.persistence_label)

        self.completion_label = QLabel(
            "唯一节点说明：横向边按X合并，目标7个；纵向边按Y合并，目标3个。"
            "同一X/Y的重复记录用于平均，不会增加节点数量。"
        )
        self.completion_label.setWordWrap(True)
        self.completion_label.setStyleSheet(
            "padding:6px;border:1px solid #607d8b;border-radius:3px;color:#cfd8dc"
        )
        left.addWidget(self.completion_label)

        self.table = QTableWidget(len(EDGE_ORDER), 8)
        self.table.setHorizontalHeaderLabels((
            "边", "唯一节点", "推荐目标", "最近记录有效帧", "应用状态",
            "LOO RMS/mm(诊断)", "索引范围", "毫米范围"
        ))
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        left.addWidget(self.table, 1)

        fit_group = QGroupBox("八边标定整体物理效果")
        fit_layout = QVBoxLayout(fit_group)
        edge_row = QHBoxLayout()
        self.edge_box = QComboBox()
        for edge in EDGE_ORDER:
            self.edge_box.addItem(EDGE_LABELS[edge], edge)
        edge_row.addWidget(QLabel("下方明细查看边")); edge_row.addWidget(self.edge_box); edge_row.addStretch(1)
        fit_layout.addLayout(edge_row)
        self.plot = pg.PlotWidget()
        self.plot.setBackground("#101820")
        self.plot.showGrid(x=True, y=True, alpha=0.22)
        self.plot.setAspectLocked(True)
        self.plot.setLabel("bottom", "物理 X 坐标", units="mm")
        self.plot.setLabel("left", "物理 Y 坐标", units="mm")
        self.plot.setXRange(-OUTER_OFFSET - 15.0, SCREEN_W + OUTER_OFFSET + 15.0, padding=0)
        self.plot.setYRange(-OUTER_OFFSET - 15.0, SCREEN_H + OUTER_OFFSET + 15.0, padding=0)
        self.plot.addLegend(offset=(12, 12), labelTextSize="10pt")
        outer_frame = QGraphicsRectItem(QRectF(-OUTER_OFFSET, -OUTER_OFFSET,
                                                ASSEMBLY_W, ASSEMBLY_H))
        outer_frame.setPen(pg.mkPen("#78909c", width=1.5))
        inner_frame = QGraphicsRectItem(QRectF(0.0, 0.0, SCREEN_W, SCREEN_H))
        inner_frame.setPen(pg.mkPen("#cfd8dc", width=1.5))
        outer_frame.setZValue(-10); inner_frame.setZValue(-10)
        self.plot.addItem(outer_frame); self.plot.addItem(inner_frame)
        self.calibration_curves = {}
        for edge in EDGE_ORDER:
            self.calibration_curves[edge] = self.plot.plot(
                [], [], pen=pg.mkPen(EDGE_COLORS[edge], width=2.4),
                symbol="o", symbolSize=9, symbolBrush=EDGE_COLORS[edge],
                symbolPen=pg.mkPen("#eceff1", width=1), name=EDGE_LABELS[edge]
            )
        fit_layout.addWidget(self.plot, 1)
        self.fit_explain = QLabel(
            "灰框＝实际外框和内屏；彩色点＝固件保存的八边唯一标定节点；"
            "同色连线＝该边节点在统一物理坐标中的覆盖范围。"
            "实线表示已应用，虚线表示节点尚未完整或尚未应用。"
        )
        self.fit_explain.setWordWrap(True)
        self.fit_explain.setStyleSheet("color:#b0bec5")
        fit_layout.addWidget(self.fit_explain)

        self.node_table = QTableWidget(0, 3)
        self.node_table.setHorizontalHeaderLabels(("节点", "滤波质心索引", "真实坐标/mm"))
        self.node_table.verticalHeader().setVisible(False)
        self.node_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.node_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.node_table.setMaximumHeight(220)
        fit_layout.addWidget(self.node_table)
        self.fit_info = QLabel("暂无节点")
        fit_layout.addWidget(self.fit_info)

        root.addWidget(controls, 5)
        root.addWidget(fit_group, 4)

        self.capture_button.clicked.connect(self._capture)
        self.apply_button.clicked.connect(lambda: self.command_callback(("calib_apply",)))
        self.clear_button.clicked.connect(self._confirm_clear)
        self.load_step_button.clicked.connect(self._load_step)
        self.prev_button.clicked.connect(lambda: self._move_step(-1))
        self.next_button.clicked.connect(lambda: self._move_step(1))
        self.edge_box.currentIndexChanged.connect(self._render_plot)
        self._load_step()

    def _load_step(self) -> None:
        x, y = self.plan[self.plan_step.value() - 1]
        self.target_x.setValue(x)
        self.target_y.setValue(y)

    def _move_step(self, delta: int) -> None:
        self.plan_step.setValue(max(1, min(len(self.plan), self.plan_step.value() + delta)))
        self._load_step()

    def _capture(self) -> None:
        self.command_callback(("calib_capture", self.target_x.value(),
                               self.target_y.value(), self.capture_count.value()))

    def _confirm_clear(self) -> None:
        answer = QMessageBox.warning(
            self, "确认清空标定",
            "此操作会清空主控当前使用的全部标定节点并擦除板载Flash。\n"
            "本机安全备份会保留，但重新开始标定前请确认确实需要清空。",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if answer == QMessageBox.Yes:
            self.command_callback(("calib_clear",))

    def set_persistence_status(self, text: str) -> None:
        self.persistence_label.setText(text)

    def update_snapshot(self, snapshot: Snapshot) -> None:
        if snapshot.params is None:
            return
        self.latest_params = snapshot.params
        p = snapshot.params
        states = {0: "空闲/未标定", 1: "固件正在采样", 2: "标定点已记录，等待应用",
                  3: "拟合已应用并保存", 4: "拟合检查未通过",
                  5: "拟合已应用，但Flash保存失败", 6: "内存已清空，但Flash擦除失败"}
        progress = ""
        if p.calibration_state == 1 and p.calibration_requested:
            done = p.calibration_requested - p.calibration_pending
            progress = f"；进度 {done}/{p.calibration_requested} 帧"
        state_text = states.get(p.calibration_state, p.calibration_state)
        if p.calibration_valid_mask != 0xFF and p.calibration_state in (3, 4):
            state_text = "部分边验证通过；八边未完整，标定映射尚未启用"
        self.state_label.setText(
            f"固件状态：{state_text}{progress}；有效边掩码 0x{p.calibration_valid_mask:02X}"
        )

        expected = {
            edge: (len(CALIB_GRID_X) if edge in ("up", "down", "in_up", "in_down")
                   else len(CALIB_GRID_Y))
            for edge in EDGE_ORDER
        }
        passed_edges = [EDGE_LABELS[e] for i, e in enumerate(EDGE_ORDER)
                        if p.calibration_valid_mask & (1 << i)]
        missing_edges = [EDGE_LABELS[e] for i, e in enumerate(EDGE_ORDER)
                         if not (p.calibration_valid_mask & (1 << i))]
        ready_full = all(
            i < len(p.calibration_point_count) and
            p.calibration_point_count[i] >= expected[edge]
            for i, edge in enumerate(EDGE_ORDER)
        )
        self.apply_button.setEnabled(ready_full and p.calibration_state != 1)
        self.apply_button.setToolTip(
            "八条边达到推荐节点数后才可应用：横向边7个X节点，纵向边3个Y节点。"
            if not ready_full else "八条边节点完整，可以执行固件检查、拟合并保存。"
        )
        completeness = "；".join(
            f"{EDGE_LABELS[e]} {p.calibration_point_count[i]}/{expected[e]}"
            for i, e in enumerate(EDGE_ORDER)
        )
        horizontal_nodes = max((p.calibration_point_count[i] for i in (0, 1, 4, 5)), default=0)
        vertical_nodes = max((p.calibration_point_count[i] for i in (2, 3, 6, 7)), default=0)
        historical_grid = horizontal_nodes * vertical_nodes
        if p.calibration_valid_mask == 0xFF:
            headline = "完整标定：8/8条边均已应用。"
            style = "padding:6px;border:1px solid #43a047;border-radius:3px;color:#a5d6a7"
        else:
            headline = (
                f"当前验证通过 {len(passed_edges)}/8 条边；为避免内外映射混用，八边标定均未启用。"
                f"验证通过：{'、'.join(passed_edges) if passed_edges else '无'}；"
                f"未通过：{'、'.join(missing_edges) if missing_edges else '无'}。"
            )
            style = "padding:6px;border:1px solid #ef6c00;border-radius:3px;color:#ffcc80"
        self.completion_label.setText(
            headline + "\n唯一节点进度：" + completeness +
            f"\n当前节点覆盖为 {horizontal_nodes}×{vertical_nodes}，对应当前 {historical_grid} 个固定标定位置；"
            "每次照射会同时记录可见的八条边，并按相同目标X/Y合并为唯一节点。"
        )
        self.completion_label.setStyleSheet(style)
        for i, edge in enumerate(EDGE_ORDER):
            raw = p.calibration_raw[i] if i < len(p.calibration_raw) else ()
            mm = p.calibration_mm[i] if i < len(p.calibration_mm) else ()
            values = (
                EDGE_LABELS[edge],
                str(p.calibration_point_count[i]) if i < len(p.calibration_point_count) else "0",
                str(expected[edge]),
                str(p.calibration_last_samples[i]) if i < len(p.calibration_last_samples) else "0",
                ("已应用" if p.calibration_valid_mask == 0xFF else
                 ("验证通过(待整体)" if p.calibration_valid_mask & (1 << i) else "未通过")),
                f"{p.calibration_rms[i]:.3f}" if i < len(p.calibration_rms) and p.calibration_rms[i] >= 0 else "-",
                f"{min(raw):.2f} … {max(raw):.2f}" if raw else "-",
                f"{min(mm):.1f} … {max(mm):.1f}" if mm else "-",
            )
            for col, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(i, col, item)
        self._render_plot()

    def _render_plot(self) -> None:
        if self.latest_params is None:
            for curve in self.calibration_curves.values():
                curve.setData([], [])
            return
        p = self.latest_params
        for edge_index, plot_edge in enumerate(EDGE_ORDER):
            mm_values = p.calibration_mm[edge_index]
            if plot_edge == "up":
                xs, ys = mm_values, [SCREEN_H + OUTER_OFFSET] * len(mm_values)
            elif plot_edge == "down":
                xs, ys = mm_values, [-OUTER_OFFSET] * len(mm_values)
            elif plot_edge == "in_up":
                xs, ys = mm_values, [SCREEN_H] * len(mm_values)
            elif plot_edge == "in_down":
                xs, ys = mm_values, [0.0] * len(mm_values)
            elif plot_edge == "left":
                xs, ys = [-OUTER_OFFSET] * len(mm_values), mm_values
            elif plot_edge == "right":
                xs, ys = [SCREEN_W + OUTER_OFFSET] * len(mm_values), mm_values
            elif plot_edge == "in_left":
                xs, ys = [0.0] * len(mm_values), mm_values
            else:
                xs, ys = [SCREEN_W] * len(mm_values), mm_values
            applied = p.calibration_valid_mask == 0xFF
            self.calibration_curves[plot_edge].setPen(pg.mkPen(
                EDGE_COLORS[plot_edge], width=2.8 if applied else 1.8,
                style=Qt.SolidLine if applied else Qt.DashLine
            ))
            self.calibration_curves[plot_edge].setData(xs, ys)

        edge = self.edge_box.currentData()
        i = EDGE_ORDER.index(edge)
        raw = p.calibration_raw[i]
        mm = p.calibration_mm[i]
        self.node_table.setRowCount(len(raw))
        for row, (raw_value, mm_value) in enumerate(zip(raw, mm), start=1):
            for col, value in enumerate((str(row), f"{raw_value:.3f}", f"{mm_value:.1f}")):
                item = QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignCenter)
                self.node_table.setItem(row - 1, col, item)
        rms = self.latest_params.calibration_rms[i]
        edge_passed = bool(self.latest_params.calibration_valid_mask & (1 << i))
        fully_applied = self.latest_params.calibration_valid_mask == 0xFF
        expected = len(CALIB_GRID_X) if edge in ("up", "down", "in_up", "in_down") else len(CALIB_GRID_Y)
        self.fit_info.setText(
            f"{EDGE_LABELS[edge]}：{len(raw)} 个固件节点；"
            f"推荐 {expected} 个；留一节点 RMS {rms:.3f} mm；当前"
            f"{'已应用' if fully_applied else ('验证通过，等待八边完整' if edge_passed else '未通过')}"
            if raw else f"{EDGE_LABELS[edge]}：暂无节点；推荐 {expected} 个"
        )


class UnifiedWindow(QMainWindow):
    def __init__(self, initial_port: Optional[str] = None):
        super().__init__()
        self.setWindowTitle("八边光学膜 综合产品调试台")
        self.resize(1800, 1000)
        self.receiver: Optional[SerialReceiver] = None
        self.last_received_at = 0.0
        self.last_sequence: Optional[int] = None
        self.latest_snapshot: Optional[Snapshot] = None
        self.trail = deque(maxlen=300)
        self.recording = False
        self.record_rows = []
        self.settings = QSettings("EightEdgeOpticalFilm", "UnifiedDebugUI")
        self.calibration_backup, self.calibration_backup_time = self._load_calibration_backup()
        self._calibration_backup_signature = (
            json.dumps(self.calibration_backup, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
            if self.calibration_backup else ""
        )
        self._empty_calibration_frames = 0
        self._restore_attempted = False
        self._suppress_auto_restore = False
        self._stale_visuals_cleared = False

        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)

        connection = QGroupBox("连接与数据源")
        row = QHBoxLayout(connection)
        self.port_box = QComboBox()
        self.baud_box = QComboBox()
        self.baud_box.addItems(["115200", "230400", "460800", "921600", "1500000", "2000000"])
        self.baud_box.setCurrentText(BAUD_DEFAULT)
        self.refresh_button = QPushButton("刷新串口")
        self.connect_button = QPushButton("连接")
        self.mouse_box = QCheckBox("鼠标输出")
        self.record_button = QPushButton("开始记录")
        self.save_button = QPushButton("保存记录")
        self.snapshot_button = QPushButton("保存当前帧")
        self.stream_label = QLabel("未连接")
        self.rate_label = QLabel("0.0 FPS　0.0 KiB/s")
        self.integrity_label = QLabel("帧 0　错误 0　丢序 0")
        row.addWidget(QLabel("串口"))
        row.addWidget(self.port_box)
        row.addWidget(QLabel("波特率"))
        row.addWidget(self.baud_box)
        row.addWidget(self.refresh_button)
        row.addWidget(self.connect_button)
        row.addWidget(self.mouse_box)
        row.addWidget(self.record_button)
        row.addWidget(self.save_button)
        row.addWidget(self.snapshot_button)
        row.addSpacing(20)
        row.addWidget(self.stream_label, 1)
        row.addWidget(self.rate_label)
        row.addWidget(self.integrity_label)
        layout.addWidget(connection)

        latency_row = QHBoxLayout()
        self.device_latency = QLabel("实际出点耗时：等待主控串口完成计时")
        self.ui_latency = QLabel("UI显示耗时：等待绘制")
        for label in (self.device_latency, self.ui_latency):
            label.setWordWrap(True)
            latency_row.addWidget(label, 1)
        layout.addLayout(latency_row)
        self.geometry_controls=GeometryControls(self.send_parameters)
        layout.addWidget(self.geometry_controls)
        self.angle_summary=QLabel("入射角推测：等待新版主控数据")
        self.angle_summary.setWordWrap(True)
        layout.addWidget(self.angle_summary)
        self.tabs = QTabWidget()
        self.overview = OverviewPanel()
        self.waveforms = WaveformPanel()
        self.diagnostics = DiagnosticsPanel()
        self.signal_chain = SignalChainPanel(self.send_parameters)
        self.incidence_panel = IncidencePanel(self.send_parameters,self.angle_summary)
        self.timing_panel = TimingPanel()
        self.overview.canvas.painted.connect(self._display_painted)
        self.parameters = ParameterPanel(self.send_parameters)
        self.calibration = CalibrationPanel(self.send_parameters)
        if self.calibration_backup:
            self.calibration.set_persistence_status(
                f"板载Flash：等待固件状态；本机安全备份：{self.calibration_backup_time}"
            )
        else:
            self.calibration.set_persistence_status("板载Flash：等待固件状态；本机安全备份：尚未建立")
        monitor = QWidget()
        monitor_layout = QHBoxLayout(monitor)
        monitor_layout.setContentsMargins(2, 2, 2, 2)
        monitor_layout.setSpacing(6)
        monitor_layout.addWidget(self.overview, 6)
        monitor_layout.addWidget(self.waveforms, 5)
        self.tabs.addTab(monitor, "物理屏幕・连线・八边波形")
        self.tabs.addTab(self.incidence_panel, "入射角・局部实验")
        self.tabs.addTab(self.signal_chain, "信号链路・分层诊断")
        self.tabs.addTab(self.diagnostics, "逐传感器处理值")
        self.tabs.addTab(self.calibration, "固件几何标定")
        self.tabs.addTab(self.parameters, "固件调参")
        self.tabs.addTab(self.timing_panel, "采集与报点耗时")
        layout.addWidget(self.tabs, 1)

        self.setStatusBar(QStatusBar())
        self.statusBar().showMessage("波形、质心和交点由固件提供；范围辅助层仅做显示稳定确认，不参与定位")
        self.refresh_button.clicked.connect(lambda: self.refresh_ports())
        self.connect_button.clicked.connect(self.toggle_connection)
        self.record_button.clicked.connect(self.toggle_recording)
        self.save_button.clicked.connect(self.save_recording)
        self.snapshot_button.clicked.connect(self.save_snapshot)
        self.refresh_ports(initial_port)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_view)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.start(4)
        self._ui_font_px = 0
        QTimer.singleShot(0, self._apply_adaptive_fonts)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._apply_adaptive_fonts()

    def _apply_adaptive_fonts(self) -> None:
        """Scale controls and plot text with the window, within usable limits."""
        scale = min(self.width() / 1800.0, self.height() / 1000.0)
        font_px = max(11, min(20, int(round(12.0 * scale))))
        if font_px == self._ui_font_px:
            return
        self._ui_font_px = font_px
        self.setStyleSheet(
            f"QWidget{{font-size:{font_px}px;}} "
            f"QGroupBox{{font-weight:600;margin-top:{max(8, font_px - 3)}px;}} "
            "QGroupBox::title{subcontrol-origin:margin;left:8px;padding:0 4px;} "
            f"QTableWidget{{font-size:{font_px}px;}} "
            f"QHeaderView::section{{font-size:{font_px}px;padding:{max(3, font_px // 3)}px;}}"
        )
        plot_font = QFont()
        plot_font.setPixelSize(max(10, font_px - 1))
        for plot in self.findChildren(pg.PlotWidget):
            item = plot.getPlotItem()
            for axis_name in ("left", "bottom", "top", "right"):
                axis = item.getAxis(axis_name)
                axis.setStyle(tickFont=plot_font)
                axis.label.setFont(plot_font)
            if item.titleLabel is not None:
                item.titleLabel.item.setFont(plot_font)

    @staticmethod
    def _calibration_backup_from_params(p: RuntimeValues) -> Optional[dict]:
        """Serialize a complete eight-edge node set without fitting it in UI.

        A complete set that fails strict firmware validation is still worth
        preserving before a diagnostic firmware update.  The receiving
        firmware always revalidates imported nodes before it writes Flash.
        """
        if p.calibration_state not in (2, 3, 4):
            return None
        if len(p.calibration_point_count) != len(EDGE_ORDER):
            return None
        edges = []
        for i, edge in enumerate(EDGE_ORDER):
            count = int(p.calibration_point_count[i])
            expected = len(CALIB_GRID_X) if edge in ("up", "down", "in_up", "in_down") else len(CALIB_GRID_Y)
            raw = list(p.calibration_raw[i]) if i < len(p.calibration_raw) else []
            mm = list(p.calibration_mm[i]) if i < len(p.calibration_mm) else []
            if count < expected or count > CALIB_MAX_POINTS or len(raw) != count or len(mm) != count:
                return None
            if not all(math.isfinite(v) for v in raw + mm):
                return None
            edges.append({"edge": edge, "count": count, "raw": raw, "mm": mm})
        return {"schema": 5, "layout": "vertical-joint-7x3-30_35-35_30",
                "estimator": "filtered_centroid", "valid_mask": 0xFF,
                "source_valid_mask": int(p.calibration_valid_mask),
                "edges": edges}

    def _load_calibration_backup(self) -> tuple[Optional[dict], str]:
        text = self.settings.value("calibration/record_v5_vertical_joint", "", type=str)
        saved_at = self.settings.value("calibration/saved_at_v5", "未知时间", type=str)
        if not text:
            return None, saved_at
        try:
            record = json.loads(text)
            if (record.get("schema") != 5 or
                    record.get("layout") != "vertical-joint-7x3-30_35-35_30" or
                    record.get("estimator") != "filtered_centroid" or
                    record.get("valid_mask") != 0xFF):
                return None, saved_at
            edges = record.get("edges", [])
            if len(edges) != len(EDGE_ORDER):
                return None, saved_at
            for i, item in enumerate(edges):
                count = int(item.get("count", 0))
                raw = item.get("raw", [])
                mm = item.get("mm", [])
                if item.get("edge") != EDGE_ORDER[i] or not (2 <= count <= CALIB_MAX_POINTS):
                    return None, saved_at
                if len(raw) != count or len(mm) != count:
                    return None, saved_at
                if not all(math.isfinite(float(v)) for v in raw + mm):
                    return None, saved_at
            return record, saved_at
        except (TypeError, ValueError, json.JSONDecodeError):
            return None, saved_at

    def _save_calibration_backup(self, p: RuntimeValues) -> bool:
        record = self._calibration_backup_from_params(p)
        if record is None:
            return False
        signature = json.dumps(record, ensure_ascii=False, sort_keys=True, separators=(",", ":"))
        if signature != self._calibration_backup_signature:
            saved_at = QDateTime.currentDateTime().toString("yyyy-MM-dd HH:mm:ss")
            self.settings.setValue("calibration/record_v5_vertical_joint", signature)
            self.settings.setValue("calibration/saved_at_v5", saved_at)
            self.settings.sync()
            self.calibration_backup = record
            self.calibration_backup_time = saved_at
            self._calibration_backup_signature = signature
        return True

    def _handle_calibration_persistence(self, p: Optional[RuntimeValues]) -> None:
        if p is None:
            return
        if self._save_calibration_backup(p):
            self._empty_calibration_frames = 0
            if p.calibration_valid_mask == 0xFF:
                status = "板载Flash：完整标定已加载并正在应用"
            else:
                status = (f"板载Flash：当前验证通过 {p.calibration_valid_mask.bit_count()}/8；"
                          "完整八边节点已作本机调试备份")
            self.calibration.set_persistence_status(
                f"{status}；本机安全备份：{self.calibration_backup_time}")
            return
        counts = tuple(p.calibration_point_count)
        flash_empty = p.calibration_valid_mask == 0 and counts and not any(counts)
        if flash_empty and self.calibration_backup:
            self._empty_calibration_frames += 1
            if (self._empty_calibration_frames >= 3 and not self._restore_attempted
                    and not self._suppress_auto_restore):
                self._restore_attempted = True
                self.calibration.set_persistence_status(
                    f"板载Flash：空；正在从本机安全备份 {self.calibration_backup_time} 恢复并重新应用…"
                )
                self.send_parameters(("calib_restore", self.calibration_backup))
            elif not self._restore_attempted:
                self.calibration.set_persistence_status(
                    f"板载Flash：空；本机安全备份：{self.calibration_backup_time}，等待自动恢复"
                )
            return
        self._empty_calibration_frames = 0
        if self.calibration_backup:
            self.calibration.set_persistence_status(
                f"板载Flash：当前为未完成/未应用状态；本机安全备份仍保留：{self.calibration_backup_time}"
            )
        else:
            self.calibration.set_persistence_status("板载Flash：当前无完整标定；本机安全备份：尚未建立")

    def refresh_ports(self, select: Optional[str] = None) -> None:
        current = select or self.port_box.currentText()
        self.port_box.clear()
        if not SERIAL_OK:
            self.stream_label.setText("缺少 pyserial")
            return
        infos = list(list_ports.comports())
        ports = []
        # Enumerate without opening devices: probing toggles DTR/RTS and
        # hides occupied ports, making a normal refresh disruptive.
        for info in infos:
            device = info.device
            if self.receiver is not None and device == self.receiver.port:
                ports.append(device)
                continue
            ports.append(device)
        self.port_box.addItems(ports)
        if current in ports:
            self.port_box.setCurrentText(current)
        else:
            usb_ports = [p.device for p in infos
                         if p.device in ports and
                         (p.vid is not None or "USB" in (p.description or "").upper())]
            if usb_ports:
                self.port_box.setCurrentText(usb_ports[0])

    def toggle_connection(self) -> None:
        if self.receiver is not None:
            self.receiver.stop()
            if self.receiver.is_alive():
                self.stream_label.setText("正在释放串口，请稍后再连接")
                return
            self.receiver = None
            self.connect_button.setText("连接")
            self.stream_label.setText("已断开")
            self.incidence_panel.invalidate()
            self.geometry_controls.invalidate()
            self.timing_panel.invalidate("已断开；时序数值为断开前最后一帧")
            self.overview.canvas.pending_timing = None
            self.device_latency.setText("实际出点耗时：已断开，等待新数据")
            self.ui_latency.setText("UI显示耗时：已断开")
            return
        if not SERIAL_OK:
            self.stream_label.setText("缺少 pyserial")
            return
        port = self.port_box.currentText().strip()
        if not port:
            self.stream_label.setText("没有可用串口")
            return
        self.receiver = SerialReceiver(port, int(self.baud_box.currentText()))
        self.device_latency.setText("实际出点耗时：等待主控计时")
        self.ui_latency.setText("UI显示耗时：等待新坐标绘制")
        self.overview.clear_trail()
        self.incidence_panel.invalidate("正在连接，等待新角度数据")
        self.geometry_controls.invalidate()
        self.receiver.start()
        self._empty_calibration_frames = 0
        self._restore_attempted = False
        self._suppress_auto_restore = False
        self._stale_visuals_cleared = False
        self.connect_button.setText("断开")
        self.stream_label.setText(f"正在打开 {port}")
        self.statusBar().showMessage("正在打开串口")

    def send_parameters(self, values) -> None:
        if self.receiver is None:
            self.statusBar().showMessage("尚未连接，参数未发送")
            return
        if isinstance(values, RuntimeValues):
            payload = struct.pack("<BBBBffff", int(values.centroid_filter),
                                  int(values.position_filter), 0, 0,
                                  values.centroid_threshold, values.position_outlier_mm,
                                  values.cross_min_conf, values.position_jump_mm)
            body = bytes((CMD_VERSION, 1)) + payload
        elif values[0] == "incidence_config":
            config=values[1]
            body=bytes((CMD_VERSION,9))+struct.pack("<4B9f",*map(int,config[:3]),0,*config[3:])
        elif values[0] == "position_mode":
            body=bytes((CMD_VERSION,10,int(values[1])))
        elif values[0] == "signal_diagnostic":
            body = bytes((CMD_VERSION, 8, int(values[1]), int(values[2])))
        elif values[0] == "calib_capture":
            body = bytes((CMD_VERSION, 2)) + struct.pack("<ffB", values[1], values[2], values[3])
        elif values[0] == "calib_clear":
            self._suppress_auto_restore = True
            body = bytes((CMD_VERSION, 3))
        elif values[0] == "calib_apply":
            body = bytes((CMD_VERSION, 4))
        elif values[0] == "calib_restore":
            record = values[1]
            bodies = [bytes((CMD_VERSION, 5))]
            for edge_index, item in enumerate(record["edges"]):
                count = int(item["count"])
                raw = tuple(float(v) for v in item["raw"])
                mm = tuple(float(v) for v in item["mm"])
                payload = struct.pack(f"<BB{count}f{count}f", edge_index, count, *raw, *mm)
                bodies.append(bytes((CMD_VERSION, 6)) + payload)
            bodies.append(bytes((CMD_VERSION, 7)))
            for restore_body in bodies:
                frame = (b"\x55\xaa" + restore_body +
                         struct.pack("<H", crc16_ccitt(restore_body)) + FOOTER)
                self.receiver.send(frame)
            self.statusBar().showMessage("已下发本机安全备份；等待固件检查、应用并写回Flash")
            return
        else:
            return
        frame = b"\x55\xaa" + body + struct.pack("<H", crc16_ccitt(body)) + FOOTER
        self.receiver.send(frame)

    def toggle_recording(self) -> None:
        self.recording = not self.recording
        self.record_button.setText("停止记录" if self.recording else "开始记录")
        if self.recording:
            self.record_rows.clear()

    def save_recording(self) -> None:
        if not self.record_rows:
            self.statusBar().showMessage("没有可保存的固件输出记录")
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存固件输出", "firmware_output.csv", "CSV (*.csv)")
        if not path:
            return
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write("host_time,sequence,tick_ms,x,y,valid,cross_x,cross_y,cross_valid\n")
            for row in self.record_rows:
                f.write(",".join(map(str, row)) + "\n")
        self.statusBar().showMessage(f"已保存 {len(self.record_rows)} 帧；内容均为固件输出")

    def save_snapshot(self) -> None:
        s = self.latest_snapshot
        if s is None:
            self.statusBar().showMessage("尚未收到诊断帧")
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存当前固件帧", "firmware_snapshot.csv", "CSV (*.csv)")
        if not path:
            return
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write("edge,index,processed\n")
            for edge in EDGE_ORDER:
                processed = s.processed.get(edge)
                count = len(processed) if processed is not None else 0
                for i in range(count):
                    pv = int(processed[i]) if processed is not None and i < len(processed) else ""
                    f.write(f"{edge},{i},{pv}\n")
        self.statusBar().showMessage("已保存固件原样数据；未做任何重算")

    def _display_painted(self, values) -> None:
        seq, decode, queue, update, wait, paint, total = values
        self.ui_latency.setText(f"UI显示耗时：{total:.2f} ms（解码完成→Qt绘制结束，帧{seq}）")
        self.ui_latency.setToolTip("主机单调高精度计时；不含USB传输、显示器刷新或固件滤波动态滞后。")
        self.timing_panel.ui_output.setText(
            f"UI帧{seq}：解码 {decode:.3f} ms；解码后等待 {queue:.3f} ms；"
            f"更新坐标图 {update:.3f} ms；等待绘制 {wait:.3f} ms；"
            f"Qt绘制 {paint:.3f} ms；解码完成→绘制结束 {total:.3f} ms。"
            "此值不是显示器发光时间，不能与其他帧的串口耗时直接相加。")

    def _show_device_latency(self, snapshot) -> None:
        if snapshot.fast_position:
            compute = snapshot.compute_us
            seq, us, flags = snapshot.output_sequence, snapshot.output_us, snapshot.output_flags
        elif snapshot.timing:
            t = snapshot.timing
            compute = t.stages_us[7]
            seq, us, flags = t.output_sequence, t.output_us, t.output_flags
        else:
            self.device_latency.setText("实际出点耗时：当前固件未提供计时")
            return
        done = f"{us/1000:.3f} ms，已发送帧{seq}" if flags & 1 else "等待串口TC"
        state = "保持旧点" if flags & 4 else "新点有效" if flags & 2 else "无效状态"
        self.device_latency.setText(
            f"实际出点耗时：{done}（同步→UART完成，{state}）；"
            f"当前帧计算完成 {compute/1000:.3f} ms")
        self.device_latency.setToolTip("主控DWT/串口TC实测；不含激光变化等待下一次采样、滤波动态滞后、USB和屏幕刷新。")

    def refresh_view(self) -> None:
        if self.receiver is None:
            return
        (snapshot, fps, byte_rate, frames, errors, dropped, bytes_total,
         error, port_opened, wait_seconds, silence_seconds,
         frame_silence_seconds) = self.receiver.snapshot()
        fast = self.receiver.position_snapshot()
        synchronous=bool(snapshot and snapshot.geometry and snapshot.geometry.mode and
                         self.geometry_controls.sync_box.isChecked())
        if synchronous!=getattr(self.overview,"synchronous_geometry",False):
            self.overview.clear_trail()
            self.overview._display_token=None
            self.last_received_at=None
        self.overview.synchronous_geometry=synchronous
        self.overview.output_is_fast = fast is not None
        for point in self.receiver.take_output_points():
            if not synchronous:self.overview._append_output(*point)
            if self.recording and fast is not None:
                received, sequence, tick, position = point
                x, y, valid = position
                self.record_rows.append((received, sequence, tick, x, y, int(valid), x, y, int(valid)))
        if fast is not None and silence_seconds < 1.5:
            self.overview._update_output(fast)
            self._show_device_latency(fast)
            self.timing_panel.update_fast_position(fast)
            if snapshot is None:
                self.stream_label.setText(f"实时坐标流：帧 {fast.sequence}；等待后台波形/标定快照")
            if (self.mouse_box.isChecked() and fast.position[2] and MOUSE_OK and
                    fast.received_at != getattr(self, "_last_fast_mouse", None)):
                sw, sh = pyautogui.size()
                x, y, _ = fast.position
                pyautogui.moveTo(max(0, min(sw-1, x/SCREEN_W*sw)),
                                 max(0, min(sh-1, (1-y/SCREEN_H)*sh)), duration=0)
                self._last_fast_mouse = fast.received_at
        self.rate_label.setText(f"{fps:.1f} FPS　{byte_rate / 1024.0:.1f} KiB/s")
        self.integrity_label.setText(f"帧 {frames}　校验/格式错误 {errors}　丢序 {dropped}")
        if error:
            self.geometry_controls.invalidate()
            self.incidence_panel.invalidate("串口错误，角度已失效")
            self.overview.canvas.pending_timing = None
            self.device_latency.setText("实际出点耗时：连接失效")
            self.ui_latency.setText("UI显示耗时：连接失效")
            self.stream_label.setText("串口错误: " + error)
            self.statusBar().showMessage("连接已失效；重新插拔后点击连接重试")
            if not self.receiver.is_alive():
                self.receiver = None
                self.connect_button.setText("连接")
            return
        elif snapshot is None and fast is not None:
            self.stream_label.setText(f"实时坐标流：帧 {fast.sequence}；等待后台波形/标定快照")
            self.statusBar().showMessage("坐标优先发送；诊断数据在后台分包接收")
        elif snapshot is None:
            if not port_opened:
                self.stream_label.setText(f"正在打开 {self.receiver.port}")
                self.statusBar().showMessage("正在打开串口")
            elif bytes_total == 0:
                if wait_seconds < 2.0:
                    self.stream_label.setText(
                        f"串口已打开 {self.receiver.port}，等待固件首帧")
                else:
                    self.stream_label.setText(
                        f"串口已打开 {self.receiver.port}，但 {wait_seconds:.0f} 秒未收到任何字节")
                    self.statusBar().showMessage(
                        "端口已连接；主控没有UART输出，请检查主控运行、复位和TX接线")
            else:
                self.stream_label.setText(
                    f"已收到 {bytes_total} 字节，但尚未解析出有效固件帧")
                self.statusBar().showMessage(
                    "串口有数据但帧不匹配，请检查波特率和主控固件版本")
        elif silence_seconds >= 1.5:
            self.stream_label.setText(
                f"数据已中断 {silence_seconds:.1f} 秒；画面已清空（最后有效帧 {frames}）")
            self.statusBar().showMessage(
                "端口仍打开但主控UART已断流，请复位主控；这不是暂停画面")
            self.timing_panel.invalidate()
            self.device_latency.setText("实际出点耗时：数据中断，历史计时已失效")
            self.ui_latency.setText("UI显示耗时：数据中断")
            if not self._stale_visuals_cleared:
                empty = Snapshot(
                    time.time(), 0, 0, FLAG_PROCESSED | FLAG_CENTROIDS |
                    FLAG_POSITION | FLAG_POSITION_DEBUG,
                    {}, {}, {}, {}, (0.0, 0.0, False), None, {}, None,
                    snapshot.params, 0, 0)
                self.overview.output_is_fast = False
                self.overview.update_snapshot(empty)
                self.waveforms.update_snapshot(empty)
                self.diagnostics.update_snapshot(empty)
                self.signal_chain.update_snapshot(empty)
                self.incidence_panel.invalidate("串口断流，角度已失效")
                self.geometry_controls.invalidate()
                self._stale_visuals_cleared = True
            return
        # Coordinates and diagnostic geometry use different stream rates. In
        # same-frame mode, never overlay a fresh fast point on stale endpoints.
        if snapshot and synchronous and time.time()-snapshot.received_at>1.5:
            if not getattr(self,"_geometry_stale",False):
                empty=Snapshot(time.time(),0,0,0,{}, {}, {}, {}, (0.,0.,False),None,{},None,snapshot.params,0,0)
                self.overview.update_snapshot(empty)
                self._geometry_stale=True
            self.stream_label.setText("同帧几何诊断超过1.5秒未更新；已清空质心、连线和交点。快速坐标计时仍独立显示。")
            return
        self._geometry_stale=False
        if snapshot is None or snapshot.received_at == self.last_received_at:
            return
        self._stale_visuals_cleared = False
        self.last_received_at = snapshot.received_at
        self.latest_snapshot = snapshot
        self.geometry_controls.update_snapshot(snapshot)
        self._handle_calibration_persistence(snapshot.params)
        if snapshot.flags & (FLAG_BEFORE | FLAG_PROCESSED):
            received_edges = [EDGE_LABELS[e] for i, e in enumerate(EDGE_ORDER)
                              if snapshot.edge_seen_mask & (1 << i)]
            missing_edges = [EDGE_LABELS[e] for i, e in enumerate(EDGE_ORDER)
                             if not (snapshot.edge_seen_mask & (1 << i))]
            self.stream_label.setText(
                f"诊断流 v{snapshot.protocol_version}　序号 {snapshot.sequence}　固件时钟 {snapshot.tick_ms} ms　"
                f"帧长 {snapshot.frame_bytes} B　CAN本轮 {len(received_edges)}/8　"
                f"缺失：{'、'.join(missing_edges) if missing_edges else '无'}"
            )
        else:
            self.stream_label.setText("产品坐标流（未提供波形/质心/连线数据）")
        self.statusBar().showMessage("正在接收固件数据")
        self.overview.update_snapshot(snapshot)
        if fast is None:
            self._show_device_latency(snapshot)
        self.waveforms.update_snapshot(snapshot)
        self.diagnostics.update_snapshot(snapshot)
        self.signal_chain.update_snapshot(snapshot)
        self.incidence_panel.update_snapshot(snapshot)
        self.calibration.update_snapshot(snapshot)
        self.parameters.update_snapshot(snapshot)
        self.timing_panel.update_snapshot(snapshot, int(self.baud_box.currentText()))
        if fast is not None:
            self.overview._update_output(fast)
            self._show_device_latency(fast)
            self.timing_panel.update_fast_position(fast)
            self.stream_label.setText(self.stream_label.text() + ("　同帧观察：质心/连线/交点约5Hz；实际报点仍走快速流" if synchronous else "　坐标优先；波形/连线为低频诊断快照"))
        x, y, valid = snapshot.position
        if self.recording and fast is None:
            dbg = snapshot.debug
            self.record_rows.append((snapshot.received_at, snapshot.sequence, snapshot.tick_ms,
                                     x, y, int(valid),
                                     dbg.x_cross_out if dbg else "",
                                     dbg.y_cross_out if dbg else "",
                                     int(dbg.cross_out_valid) if dbg else 0))
        if fast is None and self.mouse_box.isChecked() and valid and MOUSE_OK:
            sw, sh = pyautogui.size()
            pyautogui.moveTo(max(0, min(sw - 1, x / SCREEN_W * sw)),
                             max(0, min(sh - 1, (1.0 - y / SCREEN_H) * sh)),
                             duration=0)

    def closeEvent(self, event) -> None:
        if self.receiver is not None:
            self.receiver.stop()
            self.receiver = None
        event.accept()


def main() -> None:
    initial_port = sys.argv[1] if len(sys.argv) > 1 else None
    pg.setConfigOptions(antialias=True)
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(
        "QWidget{font-size:12px;} QGroupBox{font-weight:600;margin-top:8px;} "
        "QGroupBox::title{subcontrol-origin:margin;left:8px;padding:0 4px;}"
    )
    window = UnifiedWindow(initial_port)
    if "--timing" in sys.argv[2:]:
        window.tabs.setCurrentWidget(window.timing_panel)
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
