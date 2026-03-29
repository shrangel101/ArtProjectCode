#!/usr/bin/env python3
"""
Raspi-Art Motor API (FastAPI) -> Raspberry Pi Pico (UART)

This keeps your existing API flow intact and adds a simple, robust
"restore last state on boot" mechanism that works when the API starts
under systemd.

Design used here:
- Persist only small restore metadata in a JSON file beside app.py
- Persist programs in SQLite as before
- On startup:
  1) open UART
  2) re-apply encoder map/invert + ratio into memory
  3) restore Pico zero-offsets saved from the last successful ZERO
  4) re-start only motors that were running before reboot

Important:
- No large redesign
- Existing endpoints stay the same
- Restore runs in a background thread with retries, which is safer for
  boot-time service startup than replaying commands immediately
"""

import re
import time
import json
import threading
import sqlite3
import signal
import atexit
import logging
from logging.handlers import RotatingFileHandler
import uuid
from pathlib import Path
from typing import List, Optional, Dict, Any, Literal

import serial
from fastapi import FastAPI, HTTPException
from fastapi import Request
from pydantic import BaseModel, Field
from fastapi.middleware.cors import CORSMiddleware

# ==============================
# CONFIG
# ==============================
PICO_PORT = "/dev/ttyAMA0"
PICO_BAUD = 115200
SERIAL_TIMEOUT_S = 0.35

DB_PATH = str(Path(__file__).with_name("motor_programs.db"))
LOG_PATH = str(Path(__file__).with_name("motor_api.log"))
STATE_PATH = str(Path(__file__).with_name("motor_restore_state.json"))

RESTORE_RETRY_COUNT = 30
RESTORE_RETRY_SLEEP_S = 1.0
RESTORE_POST_SERIAL_DELAY_S = 1.5

# ==============================
# LOGGING
# ==============================
logger = logging.getLogger("motor_api")
logger.setLevel(logging.DEBUG)

_fmt = logging.Formatter(
    fmt="%(asctime)s.%(msecs)03d [%(levelname)s] %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S",
)

_fh = RotatingFileHandler(LOG_PATH, maxBytes=5 * 1024 * 1024, backupCount=5)
_fh.setFormatter(_fmt)
_fh.setLevel(logging.DEBUG)

_sh = logging.StreamHandler()
_sh.setFormatter(_fmt)
_sh.setLevel(logging.INFO)

if not logger.handlers:
    logger.addHandler(_fh)
    logger.addHandler(_sh)

MOTORS = (1, 2, 3, 4)

HAS_ENCODER: Dict[int, bool] = {1: True, 2: True, 3: False, 4: False}
DEFAULT_ENC_MAP: Dict[int, Optional[int]] = {1: 0, 2: 1, 3: None, 4: None}
DEFAULT_ENC_INV: Dict[int, int] = {1: 0, 2: 0, 3: 0, 4: 0}
DEFAULT_RATIO: Dict[int, float] = {1: 40.0, 2: 40.0, 3: 40.0, 4: 40.0}

RPM_CLAMP = 11500
RPM_FAST_DEFAULT = 6000
RPM_SLOW = 3000
SLOW_ZONE_OUT_DEG = 8.0
STABLE_TOL_OUT_DEG = 1.5
STABLE_NEED = 2
CTRL_TICK_S = 0.05

# ==============================
# FASTAPI
# ==============================
app = FastAPI(title="Raspi-Art Motor API (Pico UART)")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.middleware("http")
async def log_requests(request: Request, call_next):
    req_id = request.headers.get("x-request-id") or uuid.uuid4().hex[:12]
    t0 = time.time()
    try:
        response = await call_next(request)
        dt_ms = int((time.time() - t0) * 1000)
        logger.info(
            f"[{req_id}] {request.client.host if request.client else '-'} {request.method} {request.url.path}"
            f"?{request.url.query if request.url.query else ''} -> {response.status_code} ({dt_ms}ms)"
        )
        response.headers["X-Request-Id"] = req_id
        return response
    except Exception as e:
        dt_ms = int((time.time() - t0) * 1000)
        logger.exception(
            f"[{req_id}] {request.client.host if request.client else '-'} {request.method} {request.url.path}"
            f"?{request.url.query if request.url.query else ''} -> EXCEPTION ({dt_ms}ms): {e}"
        )
        raise

# ==============================
# SERIAL WRAPPER
# ==============================
class PicoSerial:
    """Short-window request/response serial helper."""
    def __init__(self, port: str, baud: int):
        self.port = port
        self.baud = baud
        self.lock = threading.Lock()
        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            timeout=SERIAL_TIMEOUT_S,
            write_timeout=SERIAL_TIMEOUT_S,
        )
        time.sleep(0.2)
        self._drain()

    def _drain(self):
        try:
            while self.ser.in_waiting:
                self.ser.readline()
        except Exception:
            pass

    def send_collect(self, cmd: str, window_s: float = 0.45, max_lines: int = 40) -> List[str]:
        cmd = cmd.strip()
        if not cmd:
            return []

        with self.lock:
            self._drain()
            logger.debug(f"[UART] >> {cmd}")
            self.ser.write((cmd + "\n").encode("utf-8"))
            self.ser.flush()

            lines: List[str] = []
            t_end = time.time() + window_s
            while time.time() < t_end and len(lines) < max_lines:
                raw = self.ser.readline()
                if not raw:
                    continue
                s = raw.decode("utf-8", errors="replace").strip()
                if not s:
                    continue
                lines.append(s)

                if (
                    s == "OK"
                    or s.startswith("ERR")
                    or s.startswith("POS:")
                    or s.startswith("RAWPOS:")
                    or s.startswith("ANGLES:")
                ):
                    break

            logger.debug(f"[UART] << {lines}")
            return lines

    def send_expect_ok(self, cmd: str) -> List[str]:
        lines = self.send_collect(cmd)
        if not lines:
            raise HTTPException(status_code=504, detail=f"No response from Pico for cmd: {cmd}")
        if any(l.startswith("ERR") for l in lines):
            raise HTTPException(status_code=400, detail=" | ".join(lines))
        if not any(l == "OK" for l in lines):
            raise HTTPException(status_code=502, detail=f"Expected OK, got: {lines}")
        return lines

    def send_allow_err(self, cmd: str) -> List[str]:
        lines = self.send_collect(cmd)
        if not lines:
            raise HTTPException(status_code=504, detail=f"No response from Pico for cmd: {cmd}")
        return lines


pico: Optional[PicoSerial] = None

def require_pico() -> PicoSerial:
    if pico is None:
        raise HTTPException(status_code=503, detail=f"Pico serial not available on {PICO_PORT}")
    return pico

# ==============================
# DB (program persistence)
# ==============================
def db_init() -> None:
    logger.info(f"DB_PATH={DB_PATH}")
    con = sqlite3.connect(DB_PATH)
    try:
        con.execute(
            """
            CREATE TABLE IF NOT EXISTS motor_programs (
              motor INTEGER NOT NULL,
              mode  TEXT NOT NULL,
              program_json TEXT NOT NULL,
              updated_ts REAL NOT NULL,
              PRIMARY KEY (motor, mode)
            )
            """
        )
        con.commit()
    except Exception:
        logger.exception("DB init failed")
        raise
    finally:
        con.close()

def db_save_program(motor: int, mode: str, program: dict) -> None:
    con = sqlite3.connect(DB_PATH)
    try:
        payload = json.dumps(program)
        con.execute(
            "INSERT INTO motor_programs (motor, mode, program_json, updated_ts) VALUES (?,?,?,?) "
            "ON CONFLICT(motor, mode) DO UPDATE SET program_json=excluded.program_json, updated_ts=excluded.updated_ts",
            (motor, mode, payload, time.time()),
        )
        con.commit()
        logger.info(f"[DB] saved program motor={motor} mode={mode} bytes={len(payload)}")
    except Exception:
        logger.exception(f"[DB] save failed motor={motor} mode={mode}")
        raise
    finally:
        con.close()

def db_load_program(motor: int, mode: str) -> Optional[dict]:
    con = sqlite3.connect(DB_PATH)
    try:
        cur = con.execute("SELECT program_json FROM motor_programs WHERE motor=? AND mode=?", (motor, mode))
        row = cur.fetchone()
        if not row:
            logger.info(f"[DB] load miss motor={motor} mode={mode}")
            return None
        logger.info(f"[DB] load hit motor={motor} mode={mode} bytes={len(row[0])}")
        return json.loads(row[0])
    except Exception:
        logger.exception(f"[DB] load failed motor={motor} mode={mode}")
        raise
    finally:
        con.close()

# ==============================
# IN-MEMORY STATE / CONFIG
# ==============================
def m_id(mid: int) -> int:
    if mid < 1 or mid > 4:
        raise HTTPException(status_code=400, detail="motor id must be 1..4")
    return mid

Mode = Literal["idle", "rotation", "angular"]
_active_mode: Dict[int, Mode] = {m: "idle" for m in MOTORS}
_running: Dict[int, bool] = {m: False for m in MOTORS}
_state_lock = threading.Lock()
_restore_file_lock = threading.RLock()
_shutdown_lock = threading.Lock()
_shutdown_handled = False


def set_mode(mid: int, mode: Mode, running: bool) -> None:
    with _state_lock:
        _active_mode[mid] = mode
        _running[mid] = running

def get_mode(mid: int) -> Mode:
    with _state_lock:
        return _active_mode[mid]

def is_running(mid: int) -> bool:
    with _state_lock:
        return _running[mid]

motor_ratio: Dict[int, float] = dict(DEFAULT_RATIO)
motor_enc_map: Dict[int, Optional[int]] = dict(DEFAULT_ENC_MAP)
motor_enc_inv: Dict[int, int] = dict(DEFAULT_ENC_INV)
motor_zero_raw: Dict[int, Optional[float]] = {m: None for m in MOTORS}

_last_rpm: Dict[int, int] = {m: 0 for m in MOTORS}
_last_pos_out: Dict[int, Optional[float]] = {m: None for m in MOTORS}
_last_pos_raw: Dict[int, Optional[str]] = {m: None for m in MOTORS}
_last_target_out: Dict[int, Optional[float]] = {m: None for m in MOTORS}
_last_err_out: Dict[int, Optional[float]] = {m: None for m in MOTORS}
_last_error_msg: Dict[int, Optional[str]] = {m: None for m in MOTORS}
_last_update_ts: Dict[int, float] = {m: 0.0 for m in MOTORS}

def ui_update(mid: int, *, rpm: Optional[int] = None, pos_out: Optional[float] = None,
              pos_raw: Optional[str] = None, target_out: Optional[float] = None,
              err_out: Optional[float] = None, error_msg: Optional[str] = None) -> None:
    if rpm is not None:
        _last_rpm[mid] = int(rpm)
    if pos_out is not None:
        _last_pos_out[mid] = float(pos_out)
    if pos_raw is not None:
        _last_pos_raw[mid] = str(pos_raw)
    if target_out is not None:
        _last_target_out[mid] = float(target_out)
    if err_out is not None:
        _last_err_out[mid] = float(err_out)
    if error_msg is not None:
        _last_error_msg[mid] = error_msg
    _last_update_ts[mid] = time.time()

_stop_evt: Dict[int, threading.Event] = {}
_worker_th: Dict[int, threading.Thread] = {}

def stop_worker(mid: int) -> None:
    evt = _stop_evt.get(mid)
    th = _worker_th.get(mid)
    if evt:
        evt.set()
    if th and th.is_alive():
        th.join(timeout=1.0)
    _stop_evt.pop(mid, None)
    _worker_th.pop(mid, None)

# ==============================
# RESTORE-STATE FILE
# ==============================
def _default_restore_state() -> Dict[str, Any]:
    return {
        "version": 1,
        "motors": {
            str(mid): {
                "ratio": float(DEFAULT_RATIO[mid]),
                "enc_map": DEFAULT_ENC_MAP[mid],
                "enc_inv": int(DEFAULT_ENC_INV[mid]),
                "zero_raw": None,
                "restore_running": False,
                "restore_mode": "idle",
            }
            for mid in MOTORS
        },
        "updated_ts": time.time(),
    }

def _normalize_restore_state(data: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    base = _default_restore_state()
    if not isinstance(data, dict):
        return base

    motors_in = data.get("motors", {})
    for mid in MOTORS:
        key = str(mid)
        src = motors_in.get(key, {}) if isinstance(motors_in, dict) else {}
        dst = base["motors"][key]

        ratio = src.get("ratio", dst["ratio"])
        try:
            dst["ratio"] = float(ratio)
        except Exception:
            dst["ratio"] = float(DEFAULT_RATIO[mid])

        enc_map = src.get("enc_map", dst["enc_map"])
        dst["enc_map"] = enc_map if enc_map is None else int(enc_map)

        enc_inv = src.get("enc_inv", dst["enc_inv"])
        try:
            dst["enc_inv"] = int(enc_inv)
        except Exception:
            dst["enc_inv"] = int(DEFAULT_ENC_INV[mid])

        zero_raw = src.get("zero_raw")
        dst["zero_raw"] = None if zero_raw is None else float(zero_raw)

        restore_running = src.get("restore_running", False)
        dst["restore_running"] = bool(restore_running)

        restore_mode = src.get("restore_mode", "idle")
        dst["restore_mode"] = restore_mode if restore_mode in ("idle", "rotation", "angular") else "idle"

    base["updated_ts"] = float(data.get("updated_ts", time.time()))
    return base

def load_restore_state() -> Dict[str, Any]:
    p = Path(STATE_PATH)
    if not p.exists():
        data = _default_restore_state()
        save_restore_state(data)
        return data

    try:
        with p.open("r", encoding="utf-8") as f:
            raw = json.load(f)
        return _normalize_restore_state(raw)
    except Exception:
        logger.exception("Restore-state file load failed, using defaults")
        data = _default_restore_state()
        save_restore_state(data)
        return data

def save_restore_state(data: Dict[str, Any]) -> None:
    payload = _normalize_restore_state(data)
    payload["updated_ts"] = time.time()

    tmp_path = Path(STATE_PATH + ".tmp")
    final_path = Path(STATE_PATH)
    with _restore_file_lock:
        with tmp_path.open("w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2, sort_keys=True)
            f.flush()
        tmp_path.replace(final_path)

def sync_restore_file_from_memory() -> None:
    with _restore_file_lock:
        data = load_restore_state()
        for mid in MOTORS:
            key = str(mid)
            data["motors"][key]["ratio"] = float(motor_ratio[mid])
            data["motors"][key]["enc_map"] = motor_enc_map[mid]
            data["motors"][key]["enc_inv"] = int(motor_enc_inv[mid])
            data["motors"][key]["zero_raw"] = motor_zero_raw[mid]
            data["motors"][key]["restore_running"] = bool(is_running(mid))
            data["motors"][key]["restore_mode"] = str(get_mode(mid))
        save_restore_state(data)

def mark_restore_state(mid: int, *, restore_running: Optional[bool] = None, restore_mode: Optional[str] = None) -> None:
    with _restore_file_lock:
        data = load_restore_state()
        key = str(mid)
        data["motors"][key]["ratio"] = float(motor_ratio[mid])
        data["motors"][key]["enc_map"] = motor_enc_map[mid]
        data["motors"][key]["enc_inv"] = int(motor_enc_inv[mid])
        data["motors"][key]["zero_raw"] = motor_zero_raw[mid]
        if restore_running is not None:
            data["motors"][key]["restore_running"] = bool(restore_running)
        else:
            data["motors"][key]["restore_running"] = bool(is_running(mid))
        if restore_mode is not None:
            data["motors"][key]["restore_mode"] = restore_mode
        else:
            data["motors"][key]["restore_mode"] = str(get_mode(mid))
        save_restore_state(data)

def apply_restore_state_to_memory(data: Dict[str, Any]) -> None:
    norm = _normalize_restore_state(data)
    for mid in MOTORS:
        key = str(mid)
        item = norm["motors"][key]
        motor_ratio[mid] = float(item["ratio"])
        motor_enc_map[mid] = item["enc_map"]
        motor_enc_inv[mid] = int(item["enc_inv"])
        motor_zero_raw[mid] = item["zero_raw"]

def sync_restore_config_from_memory(*, keep_running_flags: bool = True) -> None:
    with _restore_file_lock:
        data = load_restore_state()
        for mid in MOTORS:
            key = str(mid)
            old_running = bool(data["motors"][key].get("restore_running", False))
            old_mode = str(data["motors"][key].get("restore_mode", "idle"))
            data["motors"][key]["ratio"] = float(motor_ratio[mid])
            data["motors"][key]["enc_map"] = motor_enc_map[mid]
            data["motors"][key]["enc_inv"] = int(motor_enc_inv[mid])
            data["motors"][key]["zero_raw"] = motor_zero_raw[mid]
            if keep_running_flags:
                data["motors"][key]["restore_running"] = old_running
                data["motors"][key]["restore_mode"] = old_mode
            else:
                data["motors"][key]["restore_running"] = bool(is_running(mid))
                data["motors"][key]["restore_mode"] = str(get_mode(mid))
        save_restore_state(data)

def persist_running_state_for_shutdown() -> None:
    try:
        sync_restore_config_from_memory(keep_running_flags=False)
        logger.info("[RESTORE] Saved current running state for shutdown")
    except Exception:
        logger.exception("[RESTORE] Failed to save running state during shutdown")

def stop_pico_outputs_for_shutdown() -> None:
    ps = pico
    if ps is None:
        logger.warning("[RESTORE] Pico not available during shutdown stop")
        return

    try:
        for mid in MOTORS:
            try:
                ps.send_allow_err(f"ANGTEST_STOP {mid}")
            except Exception:
                logger.exception("[RESTORE] ANGTEST_STOP failed during shutdown for motor %s", mid)
            try:
                ps.send_allow_err(f"JOG {mid} 0")
            except Exception:
                logger.exception("[RESTORE] JOG 0 failed during shutdown for motor %s", mid)

        try:
            ps.send_allow_err("STOP_ALL")
        except Exception:
            logger.exception("[RESTORE] STOP_ALL failed during shutdown")

        logger.info("[RESTORE] Sent motor stop commands for shutdown")
    except Exception:
        logger.exception("[RESTORE] Failed sending shutdown stop commands")

def handle_service_shutdown(reason: str = "shutdown") -> None:
    global _shutdown_handled
    with _shutdown_lock:
        if _shutdown_handled:
            logger.info("[RESTORE] Shutdown already handled (%s)", reason)
            return
        _shutdown_handled = True

    logger.info("[RESTORE] Handling service shutdown: %s", reason)
    persist_running_state_for_shutdown()
    stop_pico_outputs_for_shutdown()

def _signal_shutdown_handler(signum, frame):
    logger.info("[RESTORE] Caught signal %s", signum)
    handle_service_shutdown(f"signal {signum}")
    raise SystemExit(0)

# ==============================
# MODELS
# ==============================
Direction = Literal["shortest", "cw", "ccw"]

class DebugCmdReq(BaseModel):
    cmd: str

class ConfigureReq(BaseModel):
    encoder_index: int = Field(..., ge=0, le=3)
    invert: int = Field(..., ge=0, le=1)
    ratio: float = Field(..., gt=0.0)

class RotationStep(BaseModel):
    rpm: int
    duration_ms: int = Field(..., ge=0)
    direction: Optional[Literal["cw", "ccw"]] = None

class RotationStartReq(BaseModel):
    loop: bool = True
    stop_ms: int = Field(0, ge=0)
    pause_ms: int = Field(0, ge=0)
    steps: List[RotationStep] = Field(..., min_length=1, max_length=64)

class AngularStep(BaseModel):
    timeout_ms: int = Field(25000, ge=0)
    target_angle_deg: float
    rpm: int = Field(..., description="Speed magnitude or signed; clamped internally")
    duration_ms: Optional[int] = Field(0, ge=0, description="GUI legacy: treated as dwell_ms")
    dwell_ms: Optional[int] = Field(0, ge=0)
    direction: Optional[Direction] = None

class AngularStartReq(BaseModel):
    loop: bool = True
    steps: List[AngularStep] = Field(..., min_length=1, max_length=64)
    tolerance_deg: float = Field(5.0, gt=0.0)

# ==============================
# PARSERS
# ==============================
POS_RE = re.compile(r"POS:M(?P<M>\d+)=(?P<V>-?\d+(\.\d+)?)")
RAWPOS_RE = re.compile(r"RAWPOS:M(?P<M>\d+)=(?P<V>-?\d+(\.\d+)?)")

def parse_pos(lines: List[str]) -> float:
    for l in lines:
        if l.startswith("POS:"):
            m = POS_RE.search(l)
            if not m:
                raise HTTPException(status_code=502, detail=f"Bad POS format: {l}")
            return float(m.group("V"))
    raise HTTPException(status_code=502, detail=f"No POS line in response: {lines}")

def parse_raw_pos(lines: List[str]) -> float:
    for l in lines:
        if l.startswith("RAWPOS:"):
            m = RAWPOS_RE.search(l)
            if not m:
                raise HTTPException(status_code=502, detail=f"Bad RAWPOS format: {l}")
            return float(m.group("V"))
    raise HTTPException(status_code=502, detail=f"No RAWPOS line in response: {lines}")

def get_pos_enc_deg(mid: int) -> float:
    if not HAS_ENCODER.get(mid, False):
        raise HTTPException(status_code=400, detail=f"Motor {mid} has no encoder")
    ps = require_pico()
    lines = ps.send_allow_err(f"GET_POS {mid}")
    if any(l.startswith("ERR") for l in lines):
        raise HTTPException(status_code=400, detail=" | ".join(lines))
    enc_deg = parse_pos(lines)
    ui_update(mid, pos_out=enc_deg / motor_ratio[mid], pos_raw=" | ".join(lines))
    return enc_deg

def get_raw_pos_enc_deg(mid: int) -> float:
    if not HAS_ENCODER.get(mid, False):
        raise HTTPException(status_code=400, detail=f"Motor {mid} has no encoder")
    ps = require_pico()
    lines = ps.send_allow_err(f"GET_RAW_POS {mid}")
    if any(l.startswith("ERR") for l in lines):
        raise HTTPException(status_code=400, detail=" | ".join(lines))
    return parse_raw_pos(lines)

# ==============================
# ANGLE HELPERS
# ==============================
def wrap180(deg: float) -> float:
    x = (deg + 180.0) % 360.0 - 180.0
    if x == -180.0:
        return 180.0
    return x

def delta_cw(cur: float, target: float) -> float:
    return (target - cur) % 360.0

def delta_ccw(cur: float, target: float) -> float:
    return (cur - target) % 360.0

# ==============================
# WORKERS
# ==============================
def rotation_worker(mid: int, program: dict, stop_evt: threading.Event) -> None:
    ps = require_pico()
    set_mode(mid, "rotation", True)
    mark_restore_state(mid, restore_running=True, restore_mode="rotation")
    ui_update(mid, error_msg=None)

    try:
        try:
            ps.send_expect_ok(f"ANGTEST_STOP {mid}")
        except Exception:
            pass
        ps.send_expect_ok(f"JOG {mid} 0")

        pause_ms = int(program.get("stop_ms") or program.get("pause_ms") or 0)
        steps = program["steps"]
        loop = bool(program.get("loop", True))

        while not stop_evt.is_set():
            for st in steps:
                if stop_evt.is_set():
                    break

                rpm = int(st.get("rpm", 0))
                direction = st.get("direction")
                if direction in ("cw", "ccw"):
                    rpm_mag = abs(rpm)
                    rpm = rpm_mag if direction == "cw" else -rpm_mag

                dur = int(st.get("duration_ms", 0))
                ui_update(mid, rpm=rpm)

                ps.send_expect_ok(f"JOG {mid} {rpm}")
                t_end = time.time() + dur / 1000.0
                while time.time() < t_end and not stop_evt.is_set():
                    time.sleep(0.02)

                ps.send_expect_ok(f"JOG {mid} 0")
                ui_update(mid, rpm=0)

                if pause_ms > 0:
                    t_end2 = time.time() + pause_ms / 1000.0
                    while time.time() < t_end2 and not stop_evt.is_set():
                        time.sleep(0.02)

            if not loop:
                break
    except Exception as e:
        ui_update(mid, error_msg=str(e))
        logger.exception("rotation_worker failed for motor %s", mid)
    finally:
        try:
            ps.send_expect_ok(f"JOG {mid} 0")
        except Exception:
            pass
        set_mode(mid, "idle", False)
        mark_restore_state(mid, restore_running=False, restore_mode="idle")
        ui_update(mid, rpm=0)

def angular_worker(mid: int, req: AngularStartReq, stop_evt: threading.Event) -> None:
    ps = require_pico()
    if not HAS_ENCODER.get(mid, False):
        ui_update(mid, error_msg="no_encoder")
        set_mode(mid, "idle", False)
        mark_restore_state(mid, restore_running=False, restore_mode="idle")
        return

    set_mode(mid, "angular", True)
    mark_restore_state(mid, restore_running=True, restore_mode="angular")
    ui_update(mid, error_msg=None)

    try:
        try:
            ps.send_expect_ok(f"ANGTEST_STOP {mid}")
        except Exception:
            pass
        ps.send_expect_ok(f"JOG {mid} 0")

        ratio = float(motor_ratio[mid])
        tol_out = float(req.tolerance_deg)
        loop = bool(req.loop)

        def jog_once(rpm_signed: int) -> None:
            ps.send_expect_ok(f"JOG {mid} {rpm_signed}")
            ui_update(mid, rpm=rpm_signed)

        def stop_jog() -> None:
            ps.send_expect_ok(f"JOG {mid} 0")
            ui_update(mid, rpm=0)

        while not stop_evt.is_set():
            for st in req.steps:
                if stop_evt.is_set():
                    break

                target_out = float(st.target_angle_deg)
                ui_update(mid, target_out=target_out)

                direction_mode: Direction = st.direction or "shortest"
                rpm_mag = int(abs(st.rpm)) if int(st.rpm) != 0 else RPM_FAST_DEFAULT
                rpm_mag = max(1, min(RPM_CLAMP, rpm_mag))

                timeout_ms = int(st.timeout_ms or 0)
                t_end = time.time() + (timeout_ms / 1000.0 if timeout_ms else 999999)

                stable = 0
                last_cmd = None

                while time.time() < t_end and not stop_evt.is_set():
                    cur_enc = get_pos_enc_deg(mid)
                    cur_out = cur_enc / ratio

                    if direction_mode == "shortest":
                        err_out = wrap180(target_out - cur_out)
                        if abs(err_out) <= tol_out:
                            stable += 1
                        else:
                            stable = 0
                        ui_update(mid, err_out=err_out)

                        if stable >= STABLE_NEED:
                            stop_jog()
                            break

                        sign = 1 if err_out > 0 else -1
                        cmd_mag = RPM_SLOW if abs(err_out) <= SLOW_ZONE_OUT_DEG else rpm_mag
                        cmd = sign * cmd_mag

                    elif direction_mode == "cw":
                        d = delta_cw(cur_out, target_out)
                        ui_update(mid, err_out=d)
                        if d <= tol_out or abs(d - 360.0) <= tol_out:
                            stable += 1
                        else:
                            stable = 0
                        if stable >= STABLE_NEED:
                            stop_jog()
                            break
                        cmd_mag = RPM_SLOW if d <= SLOW_ZONE_OUT_DEG else rpm_mag
                        cmd = +cmd_mag

                    else:
                        d = delta_ccw(cur_out, target_out)
                        ui_update(mid, err_out=d)
                        if d <= tol_out or abs(d - 360.0) <= tol_out:
                            stable += 1
                        else:
                            stable = 0
                        if stable >= STABLE_NEED:
                            stop_jog()
                            break
                        cmd_mag = RPM_SLOW if d <= SLOW_ZONE_OUT_DEG else rpm_mag
                        cmd = -cmd_mag

                    if last_cmd != cmd:
                        jog_once(cmd)
                        last_cmd = cmd

                    time.sleep(CTRL_TICK_S)

                if stop_evt.is_set():
                    break
                stop_jog()

                dwell = int(st.dwell_ms or st.duration_ms or 0)
                if dwell > 0:
                    t_dw = time.time() + dwell / 1000.0
                    while time.time() < t_dw and not stop_evt.is_set():
                        time.sleep(0.02)

            if not loop:
                break

    except Exception as e:
        ui_update(mid, error_msg=str(e))
        logger.exception("angular_worker failed for motor %s", mid)
    finally:
        try:
            ps.send_expect_ok(f"JOG {mid} 0")
        except Exception:
            pass
        set_mode(mid, "idle", False)
        mark_restore_state(mid, restore_running=False, restore_mode="idle")
        ui_update(mid, rpm=0, target_out=None, err_out=None)

# ==============================
# INTERNAL START HELPERS
# ==============================
def start_rotation_program(mid: int, program: dict) -> None:
    stop_motor(mid)
    db_save_program(mid, "rotation", program)

    stop_evt = threading.Event()
    th = threading.Thread(target=rotation_worker, args=(mid, program, stop_evt), daemon=True)
    _stop_evt[mid] = stop_evt
    _worker_th[mid] = th
    th.start()

def start_angular_program(mid: int, program: dict) -> None:
    stop_motor(mid)

    normalized = {
        "loop": bool(program.get("loop", True)),
        "tolerance_deg": float(program.get("tolerance_deg", 5.0)),
        "steps": [
            {
                **st,
                "dwell_ms": int(st.get("dwell_ms") or st.get("duration_ms") or 0),
            }
            for st in program.get("steps", [])
        ],
    }

    db_save_program(mid, "angular", normalized)

    req = AngularStartReq(
        loop=normalized["loop"],
        tolerance_deg=normalized["tolerance_deg"],
        steps=[AngularStep(**st) for st in normalized["steps"]],
    )

    stop_evt = threading.Event()
    th = threading.Thread(target=angular_worker, args=(mid, req, stop_evt), daemon=True)
    _stop_evt[mid] = stop_evt
    _worker_th[mid] = th
    th.start()

def stop_motor(mid: int) -> None:
    ps = require_pico()
    stop_worker(mid)
    try:
        ps.send_expect_ok(f"ANGTEST_STOP {mid}")
    except Exception:
        pass
    try:
        ps.send_expect_ok(f"JOG {mid} 0")
    except Exception:
        pass
    set_mode(mid, "idle", False)
    mark_restore_state(mid, restore_running=False, restore_mode="idle")
    ui_update(mid, rpm=0, target_out=None, err_out=None)

# ==============================
# STARTUP / RESTORE
# ==============================
def wait_for_pico_ready() -> bool:
    ps = require_pico()
    for attempt in range(1, RESTORE_RETRY_COUNT + 1):
        try:
            lines = ps.send_expect_ok("PING")
            logger.info("[RESTORE] Pico ready on attempt %s: %s", attempt, lines)
            return True
        except Exception as e:
            logger.warning("[RESTORE] Pico not ready yet (attempt %s/%s): %s", attempt, RESTORE_RETRY_COUNT, e)
            time.sleep(RESTORE_RETRY_SLEEP_S)
    return False

def push_startup_mapping() -> None:
    ps = require_pico()
    for mid in MOTORS:
        if not HAS_ENCODER.get(mid, False):
            continue
        enc = motor_enc_map.get(mid)
        if enc is None:
            continue
        try:
            ps.send_expect_ok(f"MAP {mid} {int(enc)}")
            ps.send_expect_ok(f"ENCINV {mid} {int(motor_enc_inv.get(mid, 0))}")
        except Exception as e:
            logger.exception("Startup MAP/ENCINV failed for motor %s: %s", mid, e)

def restore_zero_offsets() -> None:
    ps = require_pico()
    any_sent = False
    for mid in MOTORS:
        if not HAS_ENCODER.get(mid, False):
            continue
        raw_zero = motor_zero_raw.get(mid)
        if raw_zero is None:
            logger.info("[RESTORE] No saved zero offset for motor %s", mid)
            continue
        any_sent = True
        try:
            logger.info("[RESTORE] Applying zero offset for motor %s -> %.6f", mid, raw_zero)
            ps.send_expect_ok(f"SET_ZERO_OFFSET {mid} {raw_zero:.6f}")
            logger.info("[RESTORE] Restored zero offset for motor %s -> %.6f", mid, raw_zero)
        except Exception as e:
            logger.exception("[RESTORE] Failed restoring zero offset for motor %s: %s", mid, e)
    if not any_sent:
        logger.info("[RESTORE] No zero offsets were available to restore")

def migrate_legacy_zero_offsets() -> bool:
    """
    This system uses encoder-hardware persistent zero (Modbus reg 0x0008).
    Legacy software may have stored non-zero software offsets after ZERO.
    Those values can shift position after reboot when reapplied.
    """
    changed = False
    for mid in MOTORS:
        if not HAS_ENCODER.get(mid, False):
            continue
        raw_zero = motor_zero_raw.get(mid)
        if raw_zero is None:
            continue
        if abs(float(raw_zero)) > 1e-6:
            logger.warning(
                "[RESTORE] Migrating legacy zero offset for motor %s from %.6f -> 0.000000",
                mid,
                float(raw_zero),
            )
            motor_zero_raw[mid] = 0.0
            changed = True
    if changed:
        sync_restore_file_from_memory()
    return changed

def restore_running_programs() -> None:
    state = load_restore_state()
    for mid in MOTORS:
        item = state["motors"][str(mid)]
        if not bool(item.get("restore_running", False)):
            continue

        mode = str(item.get("restore_mode", "idle"))
        if mode == "rotation":
            prog = db_load_program(mid, "rotation")
            if prog:
                logger.info("[RESTORE] Restarting motor %s rotation program", mid)
                start_rotation_program(mid, prog)
            else:
                logger.warning("[RESTORE] No saved rotation program for motor %s", mid)

        elif mode == "angular":
            prog = db_load_program(mid, "angular")
            if prog:
                logger.info("[RESTORE] Restarting motor %s angular program", mid)
                start_angular_program(mid, prog)
            else:
                logger.warning("[RESTORE] No saved angular program for motor %s", mid)

def boot_restore_worker() -> None:
    logger.info("[RESTORE] Boot restore worker started")
    try:
        if not wait_for_pico_ready():
            logger.error("[RESTORE] Pico never became ready; boot restore skipped")
            return

        time.sleep(RESTORE_POST_SERIAL_DELAY_S)

        push_startup_mapping()
        restore_zero_offsets()
        restore_running_programs()

        # Minimal reliability patch: apply offsets once more after program restore
        # so Pico definitely has the saved reference before normal status polling.
        time.sleep(0.2)
        restore_zero_offsets()

        logger.info("[RESTORE] Boot restore completed")
    except Exception:
        logger.exception("[RESTORE] Boot restore failed")



def delayed_zero_restore_worker() -> None:
    """
    Extra safety restore pass:
    - waits a bit longer for Pico/UART/systemd startup to settle
    - re-applies saved zero offsets again
    This avoids cases where early boot restore succeeds partially but the
    saved zero offset is not yet accepted by Pico.
    """
    try:
        time.sleep(2.0)
        logger.info("[RESTORE] Delayed zero restore triggered")
        if pico is None:
            logger.warning("[RESTORE] Delayed zero restore skipped: Pico not open")
            return
        if wait_for_pico_ready():
            push_startup_mapping()
            restore_zero_offsets()
            logger.info("[RESTORE] Delayed zero restore completed")
        else:
            logger.error("[RESTORE] Delayed zero restore failed: Pico not ready")
    except Exception:
        logger.exception("[RESTORE] Delayed zero restore failed")

@app.on_event("startup")
def startup() -> None:
    global pico
    logger.info(f"Logging to {LOG_PATH}")
    db_init()

    restore_state = load_restore_state()
    apply_restore_state_to_memory(restore_state)
    migrate_legacy_zero_offsets()

    try:
        pico = PicoSerial(PICO_PORT, PICO_BAUD)
    except Exception as e:
        pico = None
        logger.exception(f"Could not open Pico serial {PICO_PORT}: {e}")
        return

    try:
        push_startup_mapping()
    except Exception:
        logger.exception("Initial startup mapping push failed")

    atexit.register(persist_running_state_for_shutdown)
    try:
        signal.signal(signal.SIGTERM, _signal_shutdown_handler)
        signal.signal(signal.SIGINT, _signal_shutdown_handler)
    except Exception:
        logger.exception("Could not install shutdown signal handlers")

    sync_restore_config_from_memory(keep_running_flags=True)
    threading.Thread(target=boot_restore_worker, daemon=True).start()
    threading.Thread(target=delayed_zero_restore_worker, daemon=True).start()

@app.on_event("shutdown")
def shutdown_event() -> None:
    handle_service_shutdown("fastapi shutdown event")

# ==============================
# ENDPOINTS
# ==============================
@app.get("/health")
def health():
    ps = require_pico()
    lines = ps.send_expect_ok("PING")
    return {"status": "ok", "pico": lines}

@app.post("/debug/cmd")
def debug_cmd(req: DebugCmdReq):
    ps = require_pico()
    lines = ps.send_allow_err(req.cmd)
    return {"ok": True, "cmd": req.cmd, "resp": lines}

# -------- CONFIG --------
@app.post("/motors/{id}/configure")
def configure(id: int, req: ConfigureReq):
    ps = require_pico()
    mid = m_id(id)

    stop_motor(mid)

    motor_ratio[mid] = float(req.ratio)
    motor_enc_inv[mid] = int(req.invert)

    if HAS_ENCODER.get(mid, False):
        motor_enc_map[mid] = int(req.encoder_index)
        ps.send_expect_ok(f"MAP {mid} {int(req.encoder_index)}")
        ps.send_expect_ok(f"ENCINV {mid} {int(req.invert)}")
    else:
        motor_enc_map[mid] = None

    mark_restore_state(mid, restore_running=False, restore_mode="idle")

    return {
        "encoder_index": motor_enc_map[mid] if motor_enc_map[mid] is not None else int(req.encoder_index),
        "invert": motor_enc_inv[mid],
        "ratio": motor_ratio[mid],
    }

# -------- ZERO --------
@app.post("/motors/{id}/set_zero")
def set_zero(id: int):
    ps = require_pico()
    mid = m_id(id)
    stop_motor(mid)

    if not HAS_ENCODER.get(mid, False):
        raise HTTPException(status_code=400, detail=f"Motor {mid} has no encoder")

    last_lines: List[str] = []
    t_end = time.time() + 2.0
    while time.time() < t_end:
        lines = ps.send_allow_err(f"ZERO {mid}")
        last_lines = lines
        if any(l == "OK" for l in lines):
            try:
                # Encoder zero is persisted in hardware (Modbus reg 0x0008).
                # Keep software zero reference at exactly 0 to avoid reboot shifts.
                motor_zero_raw[mid] = 0.0
                mark_restore_state(mid, restore_running=False, restore_mode="idle")
                sync_restore_file_from_memory()
                logger.info("[ZERO] Saved raw zero for motor %s -> %.6f", mid, motor_zero_raw[mid])
            except Exception:
                logger.exception("[ZERO] Could not persist zero metadata for motor %s after ZERO", mid)
            return {"ok": True, "resp": lines}
        if any("no_encoder" in l.lower() for l in lines):
            time.sleep(0.15)
            continue
        if any(l.startswith("ERR") for l in lines):
            raise HTTPException(status_code=400, detail=" | ".join(lines))
        time.sleep(0.1)

    raise HTTPException(status_code=502, detail=f"ZERO failed: {last_lines}")

# -------- STOP --------
@app.post("/motors/{id}/stop")
def stop(id: int):
    mid = m_id(id)
    stop_motor(mid)
    return {"ok": True, "motor": mid}

@app.post("/motors/stop_all")
def stop_all():
    ps = require_pico()
    for mid in MOTORS:
        stop_motor(mid)
    lines = ps.send_expect_ok("STOP_ALL")
    return {"ok": True, "resp": lines}

# -------- ROTATION START --------
@app.post("/motors/{id}/rotation/start")
def rotation_start(id: int, req: RotationStartReq):
    mid = m_id(id)

    program = {
        "loop": bool(req.loop),
        "stop_ms": int(req.stop_ms or req.pause_ms or 0),
        "steps": [s.model_dump() for s in req.steps],
    }

    start_rotation_program(mid, program)
    return {"ok": True, "motor": mid, "mode": "rotation"}

# -------- ANGULAR START --------
@app.post("/motors/{id}/angular/start")
def angular_start(id: int, req: AngularStartReq):
    mid = m_id(id)

    program = {
        "loop": bool(req.loop),
        "tolerance_deg": float(req.tolerance_deg),
        "steps": [
            {
                **s.model_dump(),
                "dwell_ms": int(s.dwell_ms or s.duration_ms or 0),
            }
            for s in req.steps
        ],
    }

    start_angular_program(mid, program)
    return {"ok": True, "motor": mid, "mode": "angular"}

# -------- PROGRAM GET --------
@app.get("/motors/{id}/program")
def get_program(id: int, mode: Literal["rotation", "angular"]):
    mid = m_id(id)
    prog = db_load_program(mid, mode)
    return {
        "ok": True,
        "motor": mid,
        "mode": get_mode(mid),
        "programs": {mode: prog} if prog is not None else {},
    }

# -------- PROGRAM SAVE --------
class RotationProgramReq(BaseModel):
    loop: bool = True
    stop_ms: Optional[int] = 0
    pause_ms: Optional[int] = 0
    steps: List[RotationStep] = Field(default_factory=list)

class AngularProgramReq(BaseModel):
    loop: bool = True
    tolerance_deg: float = 1.0
    steps: List[AngularStep] = Field(default_factory=list)

@app.post("/motors/{id}/program")
def save_program(
    id: int,
    mode: Literal["rotation", "angular"],
    body: Dict[str, Any]
):
    mid = m_id(id)

    if mode == "rotation":
        req = RotationProgramReq(**body)
        program = {
            "loop": bool(req.loop),
            "pause_ms": int(req.pause_ms or req.stop_ms or 0),
            "steps": [s.model_dump() for s in req.steps],
        }
        db_save_program(mid, "rotation", program)
        mark_restore_state(mid)
        return {"ok": True, "motor": mid, "saved": True, "mode": mode}

    req2 = AngularProgramReq(**body)
    program2 = {
        "loop": bool(req2.loop),
        "tolerance_deg": float(req2.tolerance_deg),
        "steps": [
            {**s.model_dump(), "dwell_ms": int(s.dwell_ms or s.duration_ms or 0)}
            for s in req2.steps
        ],
    }
    db_save_program(mid, "angular", program2)
    mark_restore_state(mid)
    return {"ok": True, "motor": mid, "saved": True, "mode": mode}

# -------- STATUS --------
@app.get("/motors/{id}/status")
def get_status(id: int, mode: Optional[str] = None):
    mid = m_id(id)
    if HAS_ENCODER.get(mid, False):
        try:
            _ = get_pos_enc_deg(mid)
        except Exception as e:
            ui_update(mid, error_msg=str(e))

    rotation_prog = db_load_program(mid, "rotation")
    angular_prog = db_load_program(mid, "angular")

    return {
        "ok": True,
        "motor": mid,
        "has_encoder": bool(HAS_ENCODER.get(mid, False)),
        "encoder_index": motor_enc_map[mid] if HAS_ENCODER.get(mid, False) else None,
        "enc_invert": motor_enc_inv.get(mid, 0) if HAS_ENCODER.get(mid, False) else None,
        "dir_invert": 0,
        "mode": get_mode(mid),
        "running": bool(is_running(mid)),
        "rpm": int(_last_rpm[mid]),
        "pos_deg": _last_pos_out[mid],
        "pos_raw": _last_pos_raw[mid],
        "target_angle_deg": _last_target_out[mid],
        "err_deg": _last_err_out[mid],
        "last_error_msg": _last_error_msg[mid],
        "last_update_ts": _last_update_ts[mid],
        "programs": {
            "rotation": rotation_prog,
            "angular": angular_prog,
        },
    }

@app.get("/motors/status_all")
def status_all():
    motors: List[dict] = []
    for mid in MOTORS:
        if HAS_ENCODER.get(mid, False):
            try:
                _ = get_pos_enc_deg(mid)
            except Exception as e:
                ui_update(mid, error_msg=str(e))

        motors.append(
            {
                "motor": mid,
                "has_encoder": bool(HAS_ENCODER.get(mid, False)),
                "encoder_index": motor_enc_map[mid] if HAS_ENCODER.get(mid, False) else None,
                "enc_invert": motor_enc_inv.get(mid, 0) if HAS_ENCODER.get(mid, False) else None,
                "mode": get_mode(mid),
                "running": bool(is_running(mid)),
                "rpm": int(_last_rpm[mid]),
                "pos_deg": _last_pos_out[mid],
                "pos_raw": _last_pos_raw[mid],
                "target_angle_deg": _last_target_out[mid],
                "err_deg": _last_err_out[mid],
                "last_error_msg": _last_error_msg[mid],
                "last_update_ts": _last_update_ts[mid],
            }
        )
    return {"ok": True, "motors": motors}
