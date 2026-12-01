"""
Panel UART protocol — RPi5 daemon <-> panel ESP32 (ESP32-S3 + ST7796, QĐ 17, M2).

Contract (workflow v3.1 section 9.6; Codex rounds 2-3 #15, #44, #45; Liam approved B0 29/10;
B0 review round 1 B1, B15-B18; round 2 B23-B29; round 3 B52-B58, N12-N16; round 4 V1-V5,
Liam approved 29/10). The panel firmware (C) must mirror these layouts byte for byte (build
the frame in a byte buffer, never send a C struct with padding) and the panel rules of
PanelClient below (the reference the C code is checked against). The daemon runs in its own
process, never inside the 1 kHz loop. Version 5: 16-bit command seq that never wraps inside
a session; STATUS carries the command code of the last frame handled, so an ACK matches a
command by seq AND code (V1, V3). Version 6 (Liam 04/11, PANEL session): adds the INFO
frame (0xDF) for what M2 shows beyond STATUS; the three older layouts are unchanged, only the
version byte is 6. Revised inside v6 before any board run: INFO result_run names the run the
result lines belong to (Codex round 3 R1-R5, Liam 04/11, PANEL session: "(a) Sửa gốc + R3");
STATUS carries run_no, so every STATUS says which run it belongs to and the panel infers
nothing (Codex round 4 S1-S6, Liam 04/11, PANEL session: "A: run_no vào STATUS"; STATUS is
32 bytes, CMD and PROFILE keep their layout).

Version 7 adds EXTRA for fault, firmware and run-check information, and TRACK for
trajectory chunks. CMD, STATUS, PROFILE and INFO keep their v6 layouts and lengths.
Parsers count CRC-valid complete frames with a foreign nonzero version separately.

Frames (multi-byte fields little-endian; every frame ends with CRC-16/CCITT-FALSE,
poly 0x1021, init 0xFFFF, over all previous bytes of the frame, start byte included):

  CMD     panel -> daemon, 13 bytes
    0     0xCC
    1     version (PROTO_VERSION)
    2-5   sid        session id from the daemon; 0 in HELLO and only in HELLO
    6-7   seq        command number in this session (HELLO, PROFILES: 0, ignored)
    8     cmd        CMD_*
    9-10  arg        uint16 (HELLO: panel_boot; SELECT/START: profile index 0..PROFILE_MAX)
    11-12 crc

  STATUS  daemon -> panel, 32 bytes, ~10 Hz and after every command
    0     0xDD
    1     version
    2-5   sid           current session id (0 = none: the panel sends HELLO)
    6-7   daemon_boot   daemon epoch: when it changes the panel says HELLO again
    8-9   panel_boot    echo of the HELLO this session answers
    10-11 last_cmd_seq  seq of the last command handled (meaningless while last_result is RES_NONE)
    12    last_result   RES_* of that command; RES_NONE: no command handled in this session
    13-14 next_seq      the seq of the next command (>= SEQ_END - 1: no seq left for
                        SELECT/START, HELLO again)
    15    run_state     ST_*
    16-17 phase_ds      time in the current phase [0.1 s], saturates
    18    profile       selected profile index (PROFILE_NONE = none)
    19    outcome       OUT_* of the last finished run
    20    quality       Q_* bits
    21-22 lost          records dropped by the 1 kHz loop in this run, saturates
    23-24 data_age_ms   now - timestamp of the newest sample shown (#45), saturates; the
                        panel adds its own time since this STATUS arrived and shows NO LINK
                        when no STATUS came for NO_LINK_MS
    25    links         L_* bits
    26    error_code    0 = none (table: decided with panel M2, B19)
    27    last_cmd      CMD_* of the last command handled (0 while last_result is RES_NONE)
    28-29 run_no        the run this STATUS is about: the current run, or the last one when
                        none is active; +1 at every run start, from the panel or from the PC;
                        1..65535, never reused inside one daemon run: at 65535 START is
                        refused until the daemon restarts (new epoch; Codex round 5 T1, T2,
                        Liam 05/11: "(a) Chặn quay vòng"); 0 = no run since the run manager
                        started
    30-31 crc

  PROFILE daemon -> panel, 28 bytes, the list the panel scrolls with NAV
    0     0xDE
    1     version
    2-5   sid
    6     index
    7     count
    8-25  name, ASCII, NUL padded (18 bytes)
    26-27 crc

  INFO    daemon -> panel, 106 bytes, ~1 Hz and when it changes (v6). Text is formatted by
          the daemon; the panel draws it as it is (no tables on the panel).
    0     0xDF
    1     version
    2-5   sid
    6-7   loop_us       turnaround of the 1 kHz loop [us] in the last statistics window,
                        saturates (shown only with I_LOOP_VALID)
    8-9   overruns      missed deadlines of the 1 kHz loop in this run, saturates
    10    flags         I_* bits
    11    ctrl_src      CTRL_SRC_*: where the controller name comes from
    12-19 ctrl          controller running on the DUT, ASCII, NUL padded (8)
    20-79 result        3 lines of 20 ASCII, NUL padded: RESULT screen (metrics of the last
                        finished run); an empty line is not drawn. While a run is active
                        (ST_ACTIVE) the daemon sends no result (I_RESULT_VALID clear)
    80-81 result_run    the run (STATUS run_no) the result lines belong to; 0 = no result
                        lines (I_RESULT_VALID is set only with result_run != 0). The panel
                        shows them only under the END of that run
    82-103 error_text   ASCII, NUL padded (22): what the FAULT screen says under error_code
    104-105 crc

  EXTRA   daemon -> panel, 80 bytes, ~1 Hz and when it changes. ASCII fields are NUL padded.
    0,1   0xE0, version
    2-5   sid
    6     flags         X_FAULT_ACTIVE (fault window open), X_CHECK_VALID (check_run != 0)
    7     sha_state     SHA_NONE (show only), SHA_UNKNOWN, SHA_OK, SHA_MISMATCH, SHA_DIRTY
    8-19  dut_sha       12 ASCII firmware SHA characters
    20-27 dut_env       8 ASCII firmware environment characters
    28-49 fault_text    22 ASCII characters naming the open fault window
    50    check_code    CHK_NONE, CHK_CLEAN, CHK_CLEAN_NO_SPIFIX (H7 UART unavailable),
                        CHK_BAD, CHK_INCONCLUSIVE or CHK_RUNNING
    51-52 check_run     run_no to which the check belongs (0 = none)
    53-74 check_text    22 ASCII characters giving the reason
    75    reset_index   RESET DUT profile index (0xFF = none)
    76-77 reserved      zero
    78-79 crc

  TRACK   daemon -> panel, 106 bytes
    0,1   0xE1, version
    2-5   sid
    6-7   run_no        1..65535, ordered as for STATUS
    8     series        TR_REF, TR_PLANT or TR_DUT
    9     chunk         0..count-1
    10    count         chunks in this series (1..16)
    11    n             points in this chunk (0..22)
    12-99 points        22 pairs of signed int16 (x_mm, y_mm), saturated on encode.
                        Slots after the first n points are zero.
    100-103 reserved    zero
    104-105 crc

Daemon rules (DaemonSession):
  * Epoch (B23, B52/N13): next_daemon_epoch() reads, increments and writes the epoch file
    under an exclusive lock, so two daemon starts never get the same epoch; a missing file is
    an error unless create=True (first start only). Preconditions it cannot check: the file
    is never restored from an older copy (that would reuse sids), and only one daemon owns
    the UART (the daemon must hold its own instance lock). sid = epoch << 16 | session.
  * HELLO (sid 0, arg = panel_boot) with the current panel_boot is a retry: same session,
    history kept; any other panel_boot opens a new session (RES_NONE, next_seq 0). A HELLO
    with sid != 0 is dropped. Assumption (B25): one panel on one UART, frames in order (FIFO),
    no copy of an old frame delivered later. Without it an old HELLO can open a new session;
    the panel then sees a sid it did not ask for and says HELLO again (PanelClient).
  * A command of another sid is dropped. Inside a session seqs are plain numbers, never
    reused (N12): SELECT/START run only at seq == next_seq and seq < SEQ_END - 1, then
    next_seq = seq + 1. STOP and SYNC are taken at next_seq or next_seq + 1 (the panel
    pre-empts a frame it sent that may still arrive) and up to seq SEQ_END - 1 (the last seq
    is kept for them, V2); next_seq then moves past them. SYNC does nothing else: it lets the
    panel skip the seq of a SELECT/START it gave up on. Any other seq is refused and changes
    nothing, so an old copy of a command (START, STOP, SELECT) never runs again.
  * The same frame as the last one handled gets the stored result back and does not run
    again; except a STOP whose result was not RES_OK / RES_NOT_IDLE: its resend runs again
    (B27, B54/N14, V4). Callbacks fail by raising or by returning RES_FAILED: both are
    RES_FAILED (effect unknown). last_cmd_seq / last_cmd / last_result are always those of
    that same last frame.
  * PROFILES (any seq) asks for the PROFILE list again: no other effect. The daemon sends the
    list after every new session and on PROFILES; an empty list is one PROFILE with count 0.
  * run() is called synchronously: it must only request actions and return at once (never
    wait for a run to end), or a STOP cannot be handled while it blocks.

Panel rules (PanelClient, B55, N14, N15): see that class.
"""
from __future__ import annotations

import os
import struct
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

PROTO_VERSION = 7

START_CMD     = 0xCC
START_STATUS  = 0xDD
START_PROFILE = 0xDE
START_INFO    = 0xDF
START_EXTRA   = 0xE0
START_TRACK   = 0xE1
LEN_CMD     = 13
LEN_STATUS  = 32
LEN_PROFILE = 28
LEN_INFO    = 106
LEN_EXTRA   = 80
LEN_TRACK   = 106
TRACK_CHUNKS_MAX = 16
TRACK_POINTS_MAX = 22
NAME_LEN    = 18
CTRL_LEN    = 8
RESULT_LINES = 3
RESULT_LEN  = 20
ERROR_TEXT_LEN = 22
RUN_NO_MAX  = 0xFFFF        # run_no counts 1..RUN_NO_MAX, never wraps in one daemon (0 = no run)
_LEN = {START_CMD: LEN_CMD, START_STATUS: LEN_STATUS, START_PROFILE: LEN_PROFILE,
        START_INFO: LEN_INFO, START_EXTRA: LEN_EXTRA, START_TRACK: LEN_TRACK}

PROFILE_MAX  = 254
PROFILE_NONE = 0xFF
NO_LINK_MS   = 500          # panel: no STATUS for this long -> NO LINK [ĐỀ XUẤT]
EPOCH_MAX    = 0xFFFF
SESSION_MAX  = 0xFFFF
SEQ_END      = 0xFFFF       # seqs are < SEQ_END; SEQ_END - 1 is kept for STOP / SYNC (V2)

# Commands (NAV only moves the panel cursor, it is not sent)
CMD_HELLO    = 0x01
CMD_PROFILES = 0x02
CMD_SYNC     = 0x03       # no effect: skips the seq of a frame the panel gave up on
CMD_SELECT   = 0x10
CMD_START    = 0x20
CMD_STOP     = 0x21
RUN_COMMANDS = (CMD_SELECT, CMD_START, CMD_STOP)

# Results
RES_NONE        = 0     # no command handled in this session yet
RES_OK          = 1
RES_BUSY        = 2     # START while a run is active, SELECT while running
RES_BAD_PROFILE = 3
RES_NOT_IDLE    = 4     # STOP with nothing to stop (harmless)
RES_UNKNOWN     = 5
RES_FAILED      = 6     # run() raised or returned it: effect unknown (B27, B54)

# Run states (workflow 9.1)
ST_IDLE, ST_PREPARE, ST_ARM, ST_RUN, ST_STOPPING, ST_END, ST_ERROR = range(7)
ST_ACTIVE = (ST_PREPARE, ST_ARM, ST_RUN, ST_STOPPING)

# Outcomes of the last run (summary.json 'outcome')
OUT_NONE, OUT_COMPLETED, OUT_USER_STOP, OUT_ERROR = range(4)

# Quality bits
Q_LOST         = 1 << 0     # 1 kHz loop dropped records
Q_SP_STALE     = 1 << 1     # setpoint older than allowed
Q_SPI_STALE    = 1 << 2     # no fresh SPI answer from the H7
Q_DUT_UNCONF   = 1 << 3     # DUT READY / stop not confirmed
Q_DATA_INVALID = 1 << 4

# Link bits (indicators on the panel)
L_RPI   = 1 << 0            # daemon alive (implicit, set by the daemon)
L_H7    = 1 << 1            # fresh SPI answers
L_ESP32 = 1 << 2            # known only after the H7 status bit exists: else '—'
L_ESP32_KNOWN = 1 << 3

# INFO flags (v6)
I_LOOP_VALID   = 1 << 0     # loop_us / overruns come from the loop statistics
I_RESULT_VALID = 1 << 1     # result lines belong to the last finished run

X_FAULT_ACTIVE = 1 << 0
X_CHECK_VALID = 1 << 1
X_WEB_RUN = 1 << 2          # run started from the web (Liam 01/12): "WEB" chip on RUN, RESULT
SHA_NONE, SHA_UNKNOWN, SHA_OK, SHA_MISMATCH, SHA_DIRTY = range(5)
CHK_NONE, CHK_CLEAN, CHK_CLEAN_NO_SPIFIX, CHK_BAD, CHK_INCONCLUSIVE, CHK_RUNNING = range(6)
TR_REF, TR_PLANT, TR_DUT = range(3)

# Where the controller name in INFO comes from (v6; workflow 9.6: load profile + level of proof)
CTRL_SRC_NONE    = 0        # unknown: the panel shows '-'
CTRL_SRC_PROFILE = 1        # from the load profile (what should have been flashed), not checked
CTRL_SRC_FW      = 2        # from the firmware identity line #FW printed by the DUT


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _seal(buf: bytearray) -> bytes:
    struct.pack_into('<H', buf, len(buf) - 2, crc16(bytes(buf[:-2])))
    return bytes(buf)


def _sat16(v) -> int:
    return max(0, min(0xFFFF, int(v)))


# ── encode / decode ───────────────────────────────────────────────────────

def encode_cmd(sid: int, seq: int, cmd: int, arg: int = 0) -> bytes:
    buf = bytearray(LEN_CMD)
    buf[0], buf[1] = START_CMD, PROTO_VERSION
    struct.pack_into('<IHBH', buf, 2, sid & 0xFFFFFFFF, seq & 0xFFFF, cmd & 0xFF, arg & 0xFFFF)
    return _seal(buf)


@dataclass
class Cmd:
    sid: int
    seq: int
    cmd: int
    arg: int


@dataclass
class Status:
    sid: int = 0
    daemon_boot: int = 0
    panel_boot: int = 0
    last_cmd_seq: int = 0
    last_result: int = RES_NONE
    next_seq: int = 0
    run_state: int = ST_IDLE
    phase_ds: int = 0
    profile: int = PROFILE_NONE
    outcome: int = OUT_NONE
    quality: int = 0
    lost: int = 0
    data_age_ms: int = 0
    links: int = L_RPI
    error_code: int = 0
    last_cmd: int = 0
    run_no: int = 0          # run this STATUS is about (0 = none yet)


@dataclass
class Profile:
    sid: int
    index: int
    count: int
    name: str


_STATUS_FMT = '<IHHHBHBHBBBHHBBBH'    # bytes 2..29


def encode_status(s: Status) -> bytes:
    buf = bytearray(LEN_STATUS)
    buf[0], buf[1] = START_STATUS, PROTO_VERSION
    struct.pack_into(_STATUS_FMT, buf, 2,
                     s.sid & 0xFFFFFFFF, s.daemon_boot & 0xFFFF, s.panel_boot & 0xFFFF,
                     s.last_cmd_seq & 0xFFFF, s.last_result & 0xFF, s.next_seq & 0xFFFF, s.run_state & 0xFF,
                     _sat16(s.phase_ds), s.profile & 0xFF, s.outcome & 0xFF, s.quality & 0xFF,
                     _sat16(s.lost), _sat16(s.data_age_ms), s.links & 0xFF, s.error_code & 0xFF,
                     s.last_cmd & 0xFF, s.run_no & 0xFFFF)
    return _seal(buf)


def encode_profile(sid: int, index: int, count: int, name: str) -> bytes:
    raw = name.encode('ascii', errors='replace')[:NAME_LEN]
    buf = bytearray(LEN_PROFILE)
    buf[0], buf[1] = START_PROFILE, PROTO_VERSION
    struct.pack_into('<IBB', buf, 2, sid & 0xFFFFFFFF, index & 0xFF, count & 0xFF)
    buf[8:8 + len(raw)] = raw
    return _seal(buf)


@dataclass
class Info:
    sid: int = 0
    loop_us: int = 0
    overruns: int = 0
    flags: int = 0
    ctrl_src: int = CTRL_SRC_NONE
    ctrl: str = ''
    result: tuple = ('', '', '')
    error_text: str = ''
    result_run: int = 0


def next_run_no(run_no: int) -> int:
    """run_no of the next run: 1..RUN_NO_MAX, never 0, never wraps (Codex round 5 T1, T2,
    Liam 05/11: "(a) Chặn quay vòng"): a run number is not used twice inside one daemon run,
    so at RUN_NO_MAX it raises OverflowError and the run manager refuses START (RES_FAILED)
    until the daemon restarts with a new epoch."""
    if run_no < 0:
        raise ValueError('run_no < 0: %d' % run_no)
    if run_no >= RUN_NO_MAX:
        raise OverflowError('run_no %d: no run number left in this daemon run, restart it'
                            % run_no)
    return run_no + 1


def _ascii(text: str, n: int) -> bytes:
    raw = text.encode('ascii', errors='replace')[:n]
    return raw + bytes(n - len(raw))


def _text(raw: bytes) -> str:
    return raw.split(b'\x00', 1)[0].decode('ascii', errors='replace')


def encode_info(i: Info) -> bytes:
    lines = tuple(i.result)[:RESULT_LINES]
    lines = lines + ('',) * (RESULT_LINES - len(lines))
    buf = bytearray(LEN_INFO)
    buf[0], buf[1] = START_INFO, PROTO_VERSION
    struct.pack_into('<IHHBB', buf, 2, i.sid & 0xFFFFFFFF, _sat16(i.loop_us), _sat16(i.overruns),
                     i.flags & 0xFF, i.ctrl_src & 0xFF)
    buf[12:20] = _ascii(i.ctrl, CTRL_LEN)
    for k, line in enumerate(lines):
        buf[20 + k * RESULT_LEN:20 + (k + 1) * RESULT_LEN] = _ascii(line, RESULT_LEN)
    struct.pack_into('<H', buf, 80, i.result_run & 0xFFFF)
    buf[82:104] = _ascii(i.error_text, ERROR_TEXT_LEN)
    return _seal(buf)


@dataclass
class Extra:
    sid: int = 0
    flags: int = 0
    sha_state: int = SHA_NONE
    dut_sha: str = ''
    dut_env: str = ''
    fault_text: str = ''
    check_code: int = CHK_NONE
    check_run: int = 0
    check_text: str = ''
    reset_index: int = PROFILE_NONE


def _check_extra(flags: int, check_run: int) -> None:
    if flags & X_CHECK_VALID and not check_run:
        raise ValueError('X_CHECK_VALID requires a nonzero check_run')


def encode_extra(e: Extra) -> bytes:
    _check_extra(e.flags, e.check_run)
    buf = bytearray(LEN_EXTRA)
    struct.pack_into('<BBIBB', buf, 0, START_EXTRA, PROTO_VERSION, e.sid, e.flags, e.sha_state)
    buf[8:20] = _ascii(e.dut_sha.partition('\0')[0], 12)
    buf[20:28] = _ascii(e.dut_env.partition('\0')[0], 8)
    buf[28:50] = _ascii(e.fault_text.partition('\0')[0], 22)
    struct.pack_into('<BH', buf, 50, e.check_code, e.check_run)
    buf[53:75] = _ascii(e.check_text.partition('\0')[0], 22)
    buf[75] = e.reset_index
    return _seal(buf)


@dataclass
class Track:
    sid: int
    run_no: int
    series: int
    chunk: int
    count: int
    points: tuple = ()

    @property
    def n(self) -> int:
        return len(self.points)


def _check_track(run_no: int, series: int, chunk: int, count: int, n: int) -> None:
    if not 1 <= run_no <= RUN_NO_MAX or not TR_REF <= series <= TR_DUT:
        raise ValueError('invalid TRACK run_no or series')
    if not 0 <= chunk < count <= TRACK_CHUNKS_MAX or not 0 <= n <= TRACK_POINTS_MAX:
        raise ValueError('invalid TRACK chunk, count or n')


def encode_track(t: Track) -> bytes:
    _check_track(t.run_no, t.series, t.chunk, t.count, t.n)
    buf = bytearray(LEN_TRACK)
    struct.pack_into('<BBIHBBBB', buf, 0, START_TRACK, PROTO_VERSION, t.sid, t.run_no,
                     t.series, t.chunk, t.count, t.n)
    for i, (x, y) in enumerate(t.points):
        struct.pack_into('<hh', buf, 12 + 4 * i, max(-32768, min(32767, x)),
                         max(-32768, min(32767, y)))
    return _seal(buf)


def decode(frame: bytes):
    """Decode a complete frame after the length, version and CRC checks."""
    start = frame[0]
    if start == START_CMD:
        return Cmd(*struct.unpack_from('<IHBH', frame, 2))
    if start == START_STATUS:
        return Status(*struct.unpack_from(_STATUS_FMT, frame, 2))
    if start == START_PROFILE:
        sid, index, count = struct.unpack_from('<IBB', frame, 2)
        name = frame[8:8 + NAME_LEN].split(b'\x00', 1)[0].decode('ascii', errors='replace')
        return Profile(sid, index, count, name)
    if start == START_INFO:
        sid, loop_us, overruns, flags, ctrl_src = struct.unpack_from('<IHHBB', frame, 2)
        result = tuple(_text(frame[20 + k * RESULT_LEN:20 + (k + 1) * RESULT_LEN])
                       for k in range(RESULT_LINES))
        result_run, = struct.unpack_from('<H', frame, 80)
        return Info(sid, loop_us, overruns, flags, ctrl_src, _text(frame[12:20]), result,
                    _text(frame[82:104]), result_run)
    if start == START_EXTRA:
        sid, flags, sha_state = struct.unpack_from('<IBB', frame, 2)
        check_code, check_run = struct.unpack_from('<BH', frame, 50)
        _check_extra(flags, check_run)
        return Extra(sid, flags, sha_state, _text(frame[8:20]), _text(frame[20:28]),
                     _text(frame[28:50]), check_code, check_run, _text(frame[53:75]), frame[75])
    if start == START_TRACK:
        sid, run_no, series, chunk, count, n = struct.unpack_from('<IHBBBB', frame, 2)
        _check_track(run_no, series, chunk, count, n)
        points = tuple(struct.iter_unpack('<hh', frame[12:12 + 4 * n]))
        return Track(sid, run_no, series, chunk, count, points)
    raise ValueError(f"unknown start byte 0x{start:02X}")


class StreamParser:
    """Byte stream -> frames. A frame with a foreign nonzero version is buffered whole like
    any frame; if its CRC passes it is counted (version_mismatch, last_foreign_version) and
    dropped, never decoded. Version zero or a bad CRC drops one byte and resyncs. A partial frame whose last byte
    arrived more than stale_s ago is dropped before new bytes are added (B28: dropping
    bytes does not make the newest buffered byte younger). This is a timeout on the
    silence between bytes, not a lifetime of a decoded command. Nothing bounds how long a
    complete frame waits in the UART path: a frame the panel gave up on can still arrive and
    run later (V1); the seq rules and PanelClient's STOP / SYNC handling account for it."""

    def __init__(self, accept=tuple(_LEN), stale_s: float = 0.05,
                 clock: Callable[[], float] = time.monotonic):
        self.accept = set(accept)
        self.stale_s = stale_s
        self.clock = clock
        self._buf = bytearray()
        self._t_last: Optional[float] = None        # arrival time of the newest buffered byte
        self.bad_frames = 0
        self.version_mismatch = 0
        self.last_foreign_version = 0
        self.skipped_bytes = 0
        self.stale_drops = 0

    def feed(self, data: bytes) -> list:
        now = self.clock()
        if self._buf and self._t_last is not None and now - self._t_last > self.stale_s:
            self.stale_drops += 1               # a cut frame (panel reset, lost bytes)
            self._buf.clear()
        if data:
            self._buf += data
            self._t_last = now
        out = []
        while self._buf:
            if self._buf[0] not in self.accept:
                del self._buf[:1]
                self.skipped_bytes += 1
                continue
            n = _LEN[self._buf[0]]
            # version 0 is never valid: drop at once. Any other foreign version waits for the
            # whole candidate (at most LEN_INFO bytes, bounded by stale_s), so a v6 frame that
            # arrives in small UART reads is still reported (design R-6; CODE_PANEL 28/11).
            # The decision depends only on the buffered bytes, never on where a read ended.
            if len(self._buf) >= 2 and self._buf[1] == 0:
                del self._buf[:1]
                self.bad_frames += 1
                continue
            if len(self._buf) < n:
                break
            frame = bytes(self._buf[:n])
            if crc16(frame[:-2]) != struct.unpack_from('<H', frame, n - 2)[0]:
                self.bad_frames += 1
                del self._buf[:1]
                continue
            del self._buf[:n]
            if frame[1] != PROTO_VERSION:
                self.version_mismatch += 1
                self.last_foreign_version = frame[1]
                continue
            try:
                out.append(decode(frame))
            except ValueError:                  # CRC valid, invalid payload fields
                self.bad_frames += 1
        return out


# ── daemon side: epoch, session and command rules ─────────────────────────

class _FileLock:
    """Exclusive lock on a lock file, between processes and threads (flock on POSIX,
    msvcrt.locking on Windows); waits up to timeout_s."""

    def __init__(self, path: str, timeout_s: float = 10.0):
        self.path = path
        self.timeout_s = timeout_s
        self.fd = None

    def __enter__(self):
        self.fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o644)
        t_end = time.monotonic() + self.timeout_s
        while True:
            try:
                if os.name == 'nt':
                    import msvcrt
                    os.lseek(self.fd, 0, os.SEEK_SET)
                    msvcrt.locking(self.fd, msvcrt.LK_NBLCK, 1)
                else:
                    import fcntl
                    fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                return self
            except OSError:
                if time.monotonic() >= t_end:
                    os.close(self.fd)
                    raise TimeoutError(f'{self.path}: lock held by another process') from None
                time.sleep(0.01)

    def __exit__(self, *exc):
        try:
            if os.name == 'nt':
                import msvcrt
                os.lseek(self.fd, 0, os.SEEK_SET)
                msvcrt.locking(self.fd, msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.fd, fcntl.LOCK_UN)
        finally:
            os.close(self.fd)


def next_daemon_epoch(path: str, create: bool = False, _after_read=None) -> int:
    """The daemon's epoch for this start: the number stored in path plus 1, written back
    (temporary file, fsync, rename) before it is used, all under an exclusive lock on
    path + '.lock' (B52/N13: two starts never read the same value). A missing file is an
    error unless create=True (the very first start: the file then counts from 0); a lost
    file must be set by hand above every epoch already used, never restarted from 0. A file
    that does not hold a number in 0..65534 is refused: an operator fixes it, the daemon
    does not guess. _after_read: test hook, called with the value read while the lock is held."""
    with _FileLock(path + '.lock'):
        try:
            with open(path, encoding='ascii') as f:
                text = f.read().strip()
        except FileNotFoundError:
            if not create:
                raise FileNotFoundError(f'{path}: daemon epoch file missing (first start: create=True; '
                                        'lost: set it by hand above every epoch used)') from None
            text = '0'
        if not (text.isascii() and text.isdigit()) or not 0 <= int(text) < EPOCH_MAX:
            raise ValueError(f'{path}: {text!r} is not a daemon epoch in 0..{EPOCH_MAX - 1}')
        if _after_read is not None:
            _after_read(int(text))
        epoch = int(text) + 1
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='ascii') as f:
            f.write(f'{epoch}\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
        if os.name != 'nt':
            fd = os.open(os.path.dirname(os.path.abspath(path)) or '.', os.O_RDONLY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
    return epoch


class DaemonSession:
    """Which commands to run. on_cmd() calls run(cmd) -> RES_* for a command that must take
    effect, and only then: run() is the one place with side effects. The result goes into the
    next STATUS through fill()."""

    RAN, REPEATED, DROPPED_SID, BAD_SEQ, HELLO, BAD_HELLO, FAILED, PROFILES = (
        'ran', 'repeated', 'dropped_sid', 'bad_seq', 'hello', 'bad_hello', 'failed', 'profiles')

    def __init__(self, epoch: int):
        if not 1 <= epoch <= EPOCH_MAX:
            raise ValueError(f'epoch {epoch} not in 1..{EPOCH_MAX} (use next_daemon_epoch)')
        self.daemon_boot = epoch
        self._session = 0
        self.sid = 0
        self.panel_boot = 0
        self.last_seq = 0
        self.last_cmd = 0
        self.last_result = RES_NONE
        self._last_key: Optional[tuple] = None     # (seq, cmd, arg) of the frame last_seq/last_result belong to
        self._last_retry = False                   # that frame was a STOP not done: its resend runs again
        self.next_seq = 0
        self.last_error: Optional[str] = None
        self.counts = {}

    def _count(self, what):
        self.counts[what] = self.counts.get(what, 0) + 1
        return what

    def _new_sid(self) -> int:
        if self._session >= SESSION_MAX:
            raise RuntimeError('session ids of this epoch used up: restart the daemon (new epoch)')
        self._session += 1
        return self.daemon_boot << 16 | self._session

    def on_cmd(self, c: Cmd, run: Callable[[Cmd], int]) -> str:
        if c.cmd == CMD_HELLO:
            if c.sid != 0:
                return self._count(self.BAD_HELLO)
            if self.sid and c.arg == self.panel_boot:
                return self._count(self.HELLO)             # retry: same session back
            self.sid = self._new_sid()
            self.panel_boot = c.arg
            self.last_seq, self.last_cmd, self.last_result = 0, 0, RES_NONE
            self._last_key, self._last_retry = None, False
            self.next_seq = 0
            return self._count(self.HELLO)
        if self.sid == 0 or c.sid != self.sid:
            return self._count(self.DROPPED_SID)
        if c.cmd == CMD_PROFILES:
            return self._count(self.PROFILES)
        key = (c.seq, c.cmd, c.arg)
        if key == self._last_key and not self._last_retry:
            return self._count(self.REPEATED)          # resent after a lost STATUS
        skip = c.cmd in (CMD_STOP, CMD_SYNC)           # may pre-empt a frame still on its way
        ok_seqs = (self.next_seq, self.next_seq + 1) if skip else (self.next_seq,)
        limit = SEQ_END if skip else SEQ_END - 1       # last seq kept for STOP / SYNC (V2)
        if (c.seq not in ok_seqs and key != self._last_key) or c.seq >= limit:
            return self._count(self.BAD_SEQ)           # not run, nothing changes (B24, N12)
        try:
            if c.cmd == CMD_SYNC:
                result = RES_OK
            else:
                result = run(c) if c.cmd in RUN_COMMANDS else RES_UNKNOWN
        except Exception as exc:                       # noqa: BLE001 (any failure of the action)
            result = RES_FAILED
            self.last_error = f'{type(exc).__name__}: {exc}'
        failed = result == RES_FAILED
        self.last_seq, self.last_cmd, self.last_result = c.seq, c.cmd, result
        self._last_key = key
        self._last_retry = c.cmd == CMD_STOP and result not in (RES_OK, RES_NOT_IDLE)   # V4
        self.next_seq = max(self.next_seq, c.seq + 1)
        return self._count(self.FAILED if failed else self.RAN)

    def fill(self, s: Status) -> Status:
        s.sid, s.daemon_boot, s.panel_boot = self.sid, self.daemon_boot, self.panel_boot
        s.last_cmd_seq, s.last_result, s.next_seq = self.last_seq, self.last_result, self.next_seq
        s.last_cmd = self.last_cmd
        return s


# ── panel side: reference state machine (B55, N14, N15, V1-V5) ────────────

RESEND_MS        = 200      # resend a command not yet acknowledged [ĐỀ XUẤT]
HELLO_RESEND_MS  = 200      # [ĐỀ XUẤT]
CMD_MAX_AGE_MS   = 3_000    # SELECT/START not acknowledged by then: given up, seq stays stale [ĐỀ XUẤT]
PROFILE_WAIT_MS  = 1_000    # PROFILE list incomplete this long after a session starts: ask again [ĐỀ XUẤT]


class PanelClient:
    """What the panel firmware does, as plain logic (no UART, no screen): the C code mirrors
    it and is checked against the same scenarios (tests/test_panel_proto.py, two ends).

      * Handshake: send HELLO(panel_boot = a random non-zero 16-bit nonce) every
        HELLO_RESEND_MS until a STATUS with sid != 0 and panel_boot == nonce arrives; other
        STATUS frames are ignored until then. Fence (W1): after every handshake the panel
        first sends SYNC at next_seq (resent until its ACK or until next_seq passes it) and
        refuses SELECT/START until then; frames are in order, so an older frame at that seq
        or below has been handled by then and its ACK can no longer be taken for a new
        command. A nonce equal to that of the current session (a panel reboot, 1 in 65 535)
        joins that session: frames sent before the reboot and still on their way run as sent
        (as they would with any nonce); the fence keeps the results at or below its seq apart
        from the new commands (V3, W1). Limit (X1): the fence proves nothing about an older
        frame at a higher seq. Such a frame may still arrive and take the seq of a new
        command, which is then not run and is shown 'unverified', never 'done'.
      * Session lost: a STATUS whose daemon_boot changed, or whose sid / panel_boot is not the
        session's (a new session opened by another HELLO), or no seq left (next_seq >=
        SEQ_END - 1 with nothing of the panel still needing the last seq) -> new nonce, HELLO
        again. A pending SELECT/START is then shown 'unverified'; a STOP stays requested and
        is sent again in the new session; a stop already acknowledged stays 'acked' and is
        confirmed by the run_state of the new session's STATUS (W2); a confirmed stop is
        forgotten (V5).
      * NO LINK: no STATUS of the session for NO_LINK_MS. Commands are not sent while there
        is no link, except STOP, which keeps being resent.
      * ACK: a STATUS of the session with last_cmd_seq == seq, last_cmd == command code and
        last_result != RES_NONE.
      * One command in flight: SELECT/START get seq = next_seq of the last STATUS (refused if
        next_seq >= SEQ_END - 1) and are resent every RESEND_MS until the ACK: shown with its
        result. If next_seq moves past the seq without an ACK, it is shown 'unverified' (it
        may or may not have run: never 'not done'). If CMD_MAX_AGE_MS passes first, it is
        shown 'unverified' and its seq stays 'stale': the frame may still arrive and run, so
        that seq is never used for another command (V1). While a seq is stale, SELECT/START
        are refused and the panel sends SYNC at stale + 1 (resent until its ACK or until
        next_seq passes it); once next_seq is past the stale seq, the old frame can no longer
        run.
      * STOP pre-empts: a pending SELECT/START is given up ('unverified', its seq stale) and
        STOP goes out at pending seq + 1; a pending SYNC is replaced by STOP at the same seq;
        with a stale seq STOP goes out at stale + 1; else at next_seq. STOP is resent until
        acknowledged with RES_OK or RES_NOT_IDLE; another result counts a failure and the
        same frame is resent (the daemon runs it again, V4); if next_seq moves past it without
        an ACK, a new STOP goes out at the new next_seq. Acknowledged is not stopped:
        stop_state becomes 'confirmed' only when a later STATUS shows a run_state that is not
        active (ST_ACTIVE); a new START, an active run_state after that, or a lost session
        clears it (V5).
      * PROFILE list: kept per session; if not all `count` entries arrived PROFILE_WAIT_MS
        after the session started (or the last request), send PROFILES. A PROFILE with
        another count than the list kept starts a new list (names of the old one dropped,
        Codex Q4).
      * INFO (v6): the newest INFO of the session is kept (`info`) and drawn as it is; INFO of
        another sid is ignored; a lost session forgets it. Nothing is sent for INFO: a missing
        INFO only leaves the fields unknown ('-').
      * EXTRA replaces the previous EXTRA of this session. TRACK keeps one run across all
        series. Each chunk replaces its slot, a count change restarts its series, and a
        higher run_no clears all series. Older runs and other sessions are ignored.
        Losing the session clears both. Neither frame causes a reply.
    tick(now_ms) and the on_* methods return the frames to send now.
    """

    def __init__(self, nonce: Callable[[], int]):
        self._nonce = nonce
        self.boot = self._new_boot()
        self.sid = 0
        self.daemon_boot: Optional[int] = None
        self.next_seq: Optional[int] = None
        self.last_status_ms: Optional[float] = None
        self.pending: Optional[dict] = None         # SELECT/START/SYNC in flight: seq, cmd, arg, t_first, t_sent
        self.stale: Optional[int] = None            # seq of a SELECT/START given up that may still arrive
        self.stop: Optional[dict] = None            # STOP in flight: seq (None until chosen), t_sent
        self.stop_state = 'none'                    # none / requested / acked / confirmed
        self.stop_failures = 0
        self.shown = []                             # what the screen reports: (what, cmd, result)
        self.profiles = {}
        self.profile_count: Optional[int] = None
        self._t_session: Optional[float] = None
        self._t_hello: Optional[float] = None
        self.fence = False                          # SYNC at next_seq still due after the handshake (W1)
        self.info: Optional[Info] = None            # newest INFO of the session (v6)
        self.extra: Optional[Extra] = None
        self.track_run_no = 0
        self._tracks: dict[int, list[Optional[tuple]]] = {}

    def _new_boot(self) -> int:
        while True:
            b = self._nonce() & 0xFFFF
            if b and b != getattr(self, 'boot', None):
                return b

    def link(self, now_ms: float) -> bool:
        return self.last_status_ms is not None and now_ms - self.last_status_ms < NO_LINK_MS

    def _give_up(self, p: dict) -> None:
        """A SELECT/START is no longer waited for; its frame may still arrive unless next_seq
        is already past it."""
        self.shown.append(('unverified', p['cmd'], None))
        if self.next_seq is None or self.next_seq <= p['seq']:
            self.stale = p['seq'] if self.stale is None else max(self.stale, p['seq'])

    # ── user actions ──
    def press(self, cmd: int, arg: int, now_ms: float) -> list:
        if cmd == CMD_STOP:
            if self.stop is not None:                         # one STOP in flight already
                return self.tick(now_ms)
            seq = None
            p = self.pending
            if p is not None and p['cmd'] == CMD_SYNC:
                seq = p['seq']                                # STOP takes the SYNC's place
            elif p is not None:
                self._give_up(p)
                seq = p['seq'] + 1
            self.pending = None
            self.stop = dict(seq=seq, t_sent=None)
            self.stop_state = 'requested'
            self.stop_failures = 0
            return self.tick(now_ms)
        if not self.sid or self.next_seq is None or not self.link(now_ms) or \
                self.pending is not None or self.stop is not None or self.stale is not None or \
                self.fence or \
                self.next_seq >= SEQ_END - 1:
            self.shown.append(('refused', cmd, None))         # busy / no link: the user retries
            return []
        if cmd == CMD_START:
            self.stop_state = 'none'                          # V5: a new run, no stop yet
        self.pending = dict(seq=self.next_seq, cmd=cmd, arg=arg, t_first=now_ms, t_sent=now_ms)
        return [encode_cmd(self.sid, self.next_seq, cmd, arg)]

    # ── time ──
    def tick(self, now_ms: float) -> list:
        out = []
        if not self.sid:
            if self._t_hello is None or now_ms - self._t_hello >= HELLO_RESEND_MS:
                self._t_hello = now_ms
                out.append(encode_cmd(0, 0, CMD_HELLO, self.boot))
            return out
        if self.stop is not None and self.next_seq is not None:
            if self.stop['seq'] is None:
                self.stop['seq'] = self.next_seq if self.stale is None else self.stale + 1
            if self.stop['t_sent'] is None or now_ms - self.stop['t_sent'] >= RESEND_MS:
                self.stop['t_sent'] = now_ms
                out.append(encode_cmd(self.sid, self.stop['seq'], CMD_STOP, 0))
        p = self.pending
        if p is not None and p['cmd'] != CMD_SYNC and now_ms - p['t_first'] >= CMD_MAX_AGE_MS:
            self._give_up(p)
            self.pending = p = None
        if p is None and self.stop is None and self.link(now_ms) and (self.stale is not None or self.fence):
            seq = self.stale + 1 if self.stale is not None else self.next_seq
            self.pending = p = dict(seq=seq, cmd=CMD_SYNC, arg=0, t_first=now_ms, t_sent=now_ms)
            out.append(encode_cmd(self.sid, seq, CMD_SYNC, 0))
        elif p is not None and self.link(now_ms) and now_ms - p['t_sent'] >= RESEND_MS:
            p['t_sent'] = now_ms
            out.append(encode_cmd(self.sid, p['seq'], p['cmd'], p['arg']))
        incomplete = self.profile_count is None or len(self.profiles) < self.profile_count
        if incomplete and self._t_session is not None:
            if now_ms - self._t_session >= PROFILE_WAIT_MS:
                self._t_session = now_ms
                out.append(encode_cmd(self.sid, 0, CMD_PROFILES, 0))
        return out

    # ── frames from the daemon ──
    def _lose_session(self, now_ms: float) -> list:
        if self.pending is not None and self.pending['cmd'] != CMD_SYNC:
            self.shown.append(('unverified', self.pending['cmd'], None))
        self.pending = None
        self.stale = None                                   # frames of the old sid are dropped
        if self.stop is not None:
            self.stop = dict(seq=None, t_sent=None)        # sent again in the new session
        elif self.stop_state == 'confirmed':
            self.stop_state = 'none'                       # 'acked' kept: confirmed in the new session (W2)
        self.fence = False
        self.boot = self._new_boot()
        self.sid, self.next_seq, self.daemon_boot = 0, None, None
        self.profiles, self.profile_count, self._t_session = {}, None, None
        self.info = None
        self.extra = None
        self.track_run_no = 0
        self._tracks.clear()
        self._t_hello = None
        return self.tick(now_ms)

    def on_status(self, st: Status, now_ms: float) -> list:
        if not self.sid:
            if st.sid and st.panel_boot == self.boot:
                self.sid, self.daemon_boot = st.sid, st.daemon_boot
                self._t_session = now_ms
                self.fence = True
            else:
                return []
        elif st.daemon_boot != self.daemon_boot or st.sid != self.sid or st.panel_boot != self.boot:
            return self._lose_session(now_ms)
        self.last_status_ms = now_ms
        self.next_seq = st.next_seq
        acked = st.last_result != RES_NONE

        def is_ack(seq, cmd):
            return acked and st.last_cmd_seq == seq and st.last_cmd == cmd

        p = self.pending
        if p is not None:
            if is_ack(p['seq'], p['cmd']):
                if p['cmd'] != CMD_SYNC:
                    self.shown.append(('done', p['cmd'], st.last_result))
                self.pending = None
            elif st.next_seq > p['seq']:
                if p['cmd'] != CMD_SYNC:
                    self.shown.append(('unverified', p['cmd'], None))
                self.pending = None
            if self.pending is None and p['cmd'] == CMD_SYNC:
                self.fence = False                          # older frames up to this seq are behind us
        if self.stale is not None and st.next_seq > self.stale:
            self.stale = None                               # the old frame can no longer run
        s = self.stop
        if s is not None and s['seq'] is not None:
            if is_ack(s['seq'], CMD_STOP):
                if st.last_result in (RES_OK, RES_NOT_IDLE):
                    self.stop = None
                    self.stop_state = 'acked'
                    self.fence = False                      # the STOP took the fence's place
                elif s['t_sent'] is not None and now_ms - s['t_sent'] < RESEND_MS:
                    pass                                    # same ACK seen again: one failure only
                else:
                    self.stop_failures += 1                 # resent by tick (daemon runs it again)
            elif st.next_seq > s['seq']:
                self.stop = dict(seq=st.next_seq, t_sent=None)    # passed without ACK: new STOP
        if self.stop_state == 'acked' and st.run_state not in ST_ACTIVE:
            self.stop_state = 'confirmed'
        elif self.stop_state == 'confirmed' and st.run_state in ST_ACTIVE:
            self.stop_state = 'none'                        # V5: a new run is active
        if st.next_seq >= SEQ_END or (st.next_seq >= SEQ_END - 1 and self.stop is None and
                                      self.pending is None and self.stale is None):
            return self._lose_session(now_ms)               # after the ACK of the last seq
        return self.tick(now_ms)

    def on_profile(self, pr: Profile) -> None:
        if self.sid and pr.sid == self.sid:
            if self.profile_count is not None and pr.count != self.profile_count:
                self.profiles = {}                  # another list: old names do not belong (Q4)
            self.profile_count = pr.count
            if pr.index < pr.count:                 # an empty list is one PROFILE with count 0
                self.profiles[pr.index] = pr.name

    def on_info(self, info: Info) -> None:
        if self.sid and info.sid == self.sid:
            self.info = info

    @property
    def has_extra(self) -> bool:
        return self.extra is not None

    def on_extra(self, extra: Extra) -> None:
        if self.sid and extra.sid == self.sid:
            self.extra = extra

    def on_track(self, t: Track) -> None:
        if not self.sid or t.sid != self.sid or t.run_no < self.track_run_no:
            return
        _check_track(t.run_no, t.series, t.chunk, t.count, t.n)
        if t.run_no != self.track_run_no:
            self._tracks.clear()
            self.track_run_no = t.run_no
        chunks = self._tracks.get(t.series)
        if chunks is None or len(chunks) != t.count:
            chunks = self._tracks[t.series] = [None] * t.count
        chunks[t.chunk] = tuple(t.points)

    def track_complete(self, series: int) -> bool:
        chunks = self._tracks.get(series)
        return chunks is not None and None not in chunks

    def track_points(self, series: int) -> tuple:
        return tuple(point for chunk in self._tracks.get(series, ()) if chunk for point in chunk)

    def track_point_count(self, series: int) -> int:
        return sum(len(chunk) for chunk in self._tracks.get(series, ()) if chunk)


# ── daemon side: non-blocking UART writer (9.6) ───────────────────────────

class TxQueue:
    """write_fn(bytes) -> number of bytes the UART took now (0 when it cannot take any; it
    must never block: the adapter maps 'would block' to 0). A frame that has started going
    out is finished before any other frame, as long as the UART keeps taking bytes; never two
    frames interleaved. Only the newest STATUS waits, and a STATUS not started yet is replaced
    by a newer one. STATUS goes before PROFILE frames, also before one already taken for
    sending that has no byte out yet (B58/N16); PROFILE frames queue up to max_profiles
    (oldest dropped) and belong to one session. INFO (v6) is kept like STATUS (only the
    newest waits) and goes after STATUS, before PROFILE, also before a PROFILE taken for
    sending that has no byte out yet (Codex P12); a STATUS also goes before an INFO taken for
    sending that has no byte out yet. clear_session() drops what belongs to the old session
    and has not started (PROFILE, INFO; Codex P13)."""

    def __init__(self, write_fn: Callable[[bytes], int], max_profiles: int = 64):
        self.write_fn = write_fn
        self._current = b''          # frame being sent
        self._sent = 0               # bytes of _current already out
        self._status: Optional[bytes] = None
        self._info: Optional[bytes] = None
        self._profiles: deque = deque()
        self.max_profiles = max_profiles
        self.dropped_status = 0
        self.dropped_profiles = 0
        self.dropped_info = 0

    def put(self, frame: bytes) -> None:
        if frame[0] == START_STATUS:
            if self._current and self._sent == 0:
                if self._current[0] == START_STATUS:
                    self.dropped_status += 1
                elif self._current[0] == START_INFO:
                    if self._info is None:
                        self._info = self._current             # waits behind the STATUS
                    else:
                        self.dropped_info += 1                 # a newer INFO already waits
                else:
                    self._profiles.appendleft(self._current)    # waits behind the STATUS
                self._current = b''
            if self._status is not None:
                self.dropped_status += 1
            self._status = frame
        elif frame[0] == START_INFO:
            if self._current and self._sent == 0 and self._current[0] == START_INFO:
                self._current = b''
                self.dropped_info += 1
            elif self._current and self._sent == 0 and self._current[0] == START_PROFILE:
                self._profiles.appendleft(self._current)        # waits behind the INFO (P12)
                self._current = b''
            if self._info is not None:
                self.dropped_info += 1
            self._info = frame
        else:
            if len(self._profiles) >= self.max_profiles:
                self._profiles.popleft()
                self.dropped_profiles += 1
            self._profiles.append(frame)

    def clear_profiles(self) -> None:
        """New session: PROFILE frames of the old one are not sent, including one taken for
        sending that has no byte out yet (B29); one already started finishes."""
        if self._current and self._current[0] == START_PROFILE and self._sent == 0:
            self._current = b''
            self.dropped_profiles += 1
        self.dropped_profiles += len(self._profiles)
        self._profiles.clear()

    def clear_session(self) -> None:
        """New session: PROFILE and INFO frames of the old one that have no byte out yet are
        not sent (P13); a frame already started finishes. STATUS is always the newest."""
        self.clear_profiles()
        if self._current and self._current[0] == START_INFO and self._sent == 0:
            self._current = b''
            self.dropped_info += 1
        if self._info is not None:
            self._info = None
            self.dropped_info += 1

    def pending(self) -> bool:
        return bool(self._current or self._status or self._info or self._profiles)

    def pump(self, max_bytes: Optional[int] = None) -> int:
        """Write what the UART takes now, at most max_bytes (a bounded amount of work per call
        of the daemon loop, B29); returns the number of bytes written."""
        total = 0
        while max_bytes is None or total < max_bytes:
            if not self._current:
                if self._status is not None:
                    self._current, self._status = self._status, None
                elif self._info is not None:
                    self._current, self._info = self._info, None
                elif self._profiles:
                    self._current = self._profiles.popleft()
                else:
                    break
                self._sent = 0
            chunk = self._current[self._sent:]
            if max_bytes is not None:
                chunk = chunk[:max_bytes - total]
            n = self.write_fn(chunk)
            if n <= 0:
                break
            self._sent += n
            total += n
            if self._sent >= len(self._current):
                self._current, self._sent = b'', 0
        return total
