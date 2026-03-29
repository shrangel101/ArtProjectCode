# ArtProjectCode Overview

This repository implements a three-device motor + encoder control stack:

- **Raspberry Pi (`app.py`)**: FastAPI API, UART command bridge to Pico, program persistence, boot restore, and high-level motor workflows.
- **Raspberry Pi Pico (`main_pico.cpp`)**: Real-time motor stepping, encoder unwrap logic, UART command interpreter, and I2C master to Arduino.
- **Arduino (`main_arduino.cpp`)**: RS485/Modbus bridge that polls encoders and exposes angle floats to Pico over I2C.

---

## System Architecture

1. Clients call API endpoints on the Raspberry Pi (HTTP).
2. `app.py` sends text commands over UART to Pico (e.g. `JOG`, `GET_POS`, `ZERO`).
3. Pico drives stepper pins and requests encoder angles from Arduino via I2C.
4. Arduino reads encoders over RS485 Modbus and returns 4 float angles to Pico.

---

## Main Responsibilities by File

## `app.py`

- Hosts API endpoints for health, configure, zero, stop, and motion programs.
- Stores per-motor config and restore metadata in `motor_restore_state.json`.
- Stores rotation/angular programs in SQLite (`motor_programs.db`).
- On startup:
  - loads restore state,
  - opens Pico UART,
  - reapplies map/invert,
  - reapplies persisted zero metadata,
  - optionally restarts running programs.

## `main_pico.cpp`

- Runs motor stepping and angular-test control loops.
- Receives 4 angles from Arduino and performs unwrap to maintain continuous position.
- Provides UART commands used by the Pi API (`MAP`, `ENCINV`, `ZERO`, `GET_POS`, `GET_RAW_POS`, etc.).
- `ZERO` command asks Arduino to set encoder hardware zero and resets local unwrap state.

## `main_arduino.cpp`

- Polls up to 4 encoders continuously over Modbus (`0x03` read).
- Handles Pico I2C requests:
  - return angle array,
  - set zero (`'Z'`) by writing Modbus register `0x0008 = 0x0001`.
- Converts raw encoder counts to degrees for Pico.

---

## Zeroing Behavior (Current)

- API `POST /motors/{id}/set_zero` sends `ZERO <motor>` to Pico.
- Pico forwards zero request to Arduino for the mapped encoder.
- Arduino writes encoder register `0x0008` so encoder zero is persisted in hardware.
- Software now stores software zero reference as `0.0` after successful hardware zero and migrates legacy non-zero software offsets to `0.0` on startup.

This avoids post-reboot drift caused by combining hardware-persisted zero with stale software offsets.

---

## Persistence

- **SQLite**: motion programs (`motor_programs.db`).
- **JSON**: restore metadata (`motor_restore_state.json`) including ratio, mapping, inversion, zero metadata, and running mode.

---

## Operational Notes

- Expected serial defaults in code:
  - Pi ↔ Pico UART: `115200`.
  - Arduino ↔ encoder RS485 Modbus: currently `9600` in code.
- Encoder map and inversion are motor-specific and restored at startup.
- Motors 1 and 2 are configured as encoder-backed in default API configuration.

---

## Typical Development/Debug Workflow

- Run API and check `/health`.
- Configure motor mapping and inversion via `/motors/{id}/configure`.
- Run `/motors/{id}/set_zero` at known physical reference.
- Use `/motors/{id}/position` and status endpoints to verify motion and angle tracking.
- Inspect `motor_api.log` for restore and UART command traces.
