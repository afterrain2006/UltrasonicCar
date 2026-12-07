#!/usr/bin/env python3
"""
SmartCar non-halting SWD telemetry reader and RAM test-mode configurator.

Uses STM32_Programmer_CLI (SWD HOTPLUG mode, non-halting) and arm-none-eabi-nm
to locate symbols in SmartCar.elf, read speed_trace / telemetry_summary without
halting the MCU main loop, export CSV, compute step/braking metrics, and set
test modes in RAM while the car is in CAR_IDLE.
"""

from __future__ import annotations

import argparse
import csv
import math
import pathlib
import struct
import subprocess
import sys
import tempfile
import time
from typing import Dict, List, Optional, Tuple

DEFAULT_ELF = pathlib.Path(__file__).resolve().parents[1] / "build" / "Debug" / "SmartCar.elf"
DEFAULT_NM = pathlib.Path(r"D:\STM32\Tools\gnu-tools-for-stm32\14.3.1+st.2\bin\arm-none-eabi-nm.exe")
DEFAULT_CLI = pathlib.Path(r"D:\STM32\Tools\programmer\2.24.0+st.1\bin\STM32_Programmer_CLI.exe")

TRACE_CAPACITY = 200
# Must match SpeedTraceSample in User/app.c (64 bytes: 3*u32 + 21*i16 + 8*u8 + 2B pad)
TRACE_FMT = "<III21h8B2x"
TRACE_SIZE = struct.calcsize(TRACE_FMT)
assert TRACE_SIZE == 64, f"Expected 64-byte SpeedTraceSample, got {TRACE_SIZE}"

# Must match RunTelemetrySummary in User/app.h (124 bytes, little-endian Cortex-M4)
SUMMARY_FMT = "<If5I8I4f8I2f5B3x"
SUMMARY_SIZE = struct.calcsize(SUMMARY_FMT)
assert SUMMARY_SIZE == 124, f"Expected 124-byte RunTelemetrySummary, got {SUMMARY_SIZE}"

# Must match FaultSnapshot in User/app.h (28 bytes: 3*u32 + u16 + i16 + u16 + 8*u8 + 2B pad)
FAULT_FMT = "<IIIHhH8B2x"
FAULT_SIZE = struct.calcsize(FAULT_FMT)
assert FAULT_SIZE == 28, f"Expected 28-byte FaultSnapshot, got {FAULT_SIZE}"

FAULT_EVENT_NAMES = {0: "NONE", 1: "INIT_REJECT", 2: "OBSTACLE_STOP", 3: "FAULT"}
CAR_STATE_NAMES = {
    0: "CAR_IDLE", 1: "CAR_TRACKING", 2: "CAR_STOPPING", 3: "CAR_WAIT_PROBE",
    4: "CAR_PROBING", 5: "CAR_FINISHED", 6: "CAR_FAULT",
}
CAR_REASON_NAMES = {
    0: "BOOT", 1: "START", 2: "OBSTACLE", 3: "STOPPED", 4: "PROBE_KEY",
    5: "COMPLETE", 6: "RUN_EN", 7: "LINE", 8: "RANGE", 9: "ENCODER",
    10: "STOP_TIMEOUT", 11: "TARGET", 12: "INTERLOCK", 13: "INIT",
}
RANGE_STATE_NAMES = {
    0: "RANGE_WAITING", 1: "RANGE_VALID", 2: "RANGE_NO_ECHO",
    3: "RANGE_BAD_PULSE", 4: "RANGE_TIMEOUT", 5: "RANGE_FAULT", 6: "RANGE_STALE",
}
IR_STATE_NAMES = {0: "IR_NORMAL", 1: "IR_LOST", 2: "IR_ALL_BLACK", 3: "IR_MULTIPLE", 4: "IR_FAULT"}

BRAKE_MODE_NAMES = {
    0: "A_COAST_BASELINE",
    1: "B1_DYNAMIC_PWM",
    2: "B2_SLOW_DECAY_MIX",
    3: "C_REVERSE_LIMITED",
}
WHEEL_BRAKE_NAMES = {0: "DRIVE", 1: "DYNAMIC", 2: "SLOW_DECAY", 3: "REVERSE"}
DRIVE_MODE_NAMES = {
    0: "OPEN_LOOP",
    1: "SPEED_PI",
    2: "CALIBRATION",
    3: "STRAIGHT_TEST",
    4: "STEP_TEST",
}
STEP_CASE_NAMES = {
    1: "ACCEL",
    2: "HIGH_TO_MID",
    3: "HIGH_TO_CURVE",
    4: "DIFF_SPEED",
    5: "SINGLE_WHEEL_BRAKE",
    6: "DECEL_COMPARE",
}


def load_symbols(elf_path: pathlib.Path, nm_path: pathlib.Path) -> Dict[str, Tuple[int, int]]:
    out = subprocess.check_output([str(nm_path), "-S", str(elf_path)], text=True)
    syms: Dict[str, Tuple[int, int]] = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4:
            addr = int(parts[0], 16)
            size = int(parts[1], 16)
            name = parts[3]
            syms[name] = (addr, size)
        elif len(parts) == 3:
            addr = int(parts[0], 16)
            name = parts[2]
            syms.setdefault(name, (addr, 0))
    return syms


def swd_read_bytes(cli_path: pathlib.Path, addr: int, size: int) -> bytes:
    # STM32_Programmer_CLI rejects non-ASCII characters in file arguments, so use
    # a pure-ASCII relative filename in the working directory.
    bin_name = f"_swd_tmp_{int(time.time() * 1000) % 1000000}.bin"
    bin_path = pathlib.Path.cwd() / bin_name
    try:
        cmd = [
            str(cli_path),
            "-c",
            "port=SWD",
            "mode=HotPlug",
            "freq=1000",
            "-u",
            f"0x{addr:08X}",
            f"0x{size:X}",
            bin_name,
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
        if res.returncode != 0:
            raise RuntimeError(f"STM32_Programmer_CLI read failed:\n{res.stdout}\n{res.stderr}")
        return bin_path.read_bytes()
    finally:
        bin_path.unlink(missing_ok=True)


def swd_write_u32(cli_path: pathlib.Path, addr: int, value: int) -> None:
    cmd = [
        str(cli_path),
        "-c",
        "port=SWD",
        "mode=HotPlug",
        "freq=1000",
        "-w32",
        f"0x{addr:08X}",
        f"0x{value & 0xFFFFFFFF:08X}",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"STM32_Programmer_CLI write failed:\n{res.stdout}\n{res.stderr}")


def swd_write_f32(cli_path: pathlib.Path, addr: int, value: float) -> None:
    raw = struct.unpack("<I", struct.pack("<f", value))[0]
    swd_write_u32(cli_path, addr, raw)


def decode_trace(raw: bytes) -> List[Dict[str, object]]:
    rows: List[Dict[str, object]] = []
    for idx in range(len(raw) // TRACE_SIZE):
        vals = struct.unpack_from(TRACE_FMT, raw, idx * TRACE_SIZE)
        seq = vals[0]
        if seq == 0:
            continue
        flags = vals[28]
        rows.append(
            {
                "seq": seq,
                "elapsed_ms": vals[1],
                "travel_mm": vals[2] / 10.0,
                "req_l": vals[3],
                "req_r": vals[4],
                "tgt_l": vals[5],
                "tgt_r": vals[6],
                "raw_l": vals[7],
                "raw_r": vals[8],
                "filt_l": vals[9],
                "filt_r": vals[10],
                "ff_l": vals[11] / 10.0,
                "ff_r": vals[12] / 10.0,
                "p_l": vals[13] / 10.0,
                "p_r": vals[14] / 10.0,
                "i_l": vals[15] / 10.0,
                "i_r": vals[16] / 10.0,
                "drive_l": vals[17] / 10.0,
                "drive_r": vals[18] / 10.0,
                "brake_l": vals[19] / 10.0,
                "brake_r": vals[20] / 10.0,
                "body_tgt": vals[21],
                "ir_err": vals[22] / 100.0,
                "ir_deriv": vals[23] / 10.0,
                "ir_raw": vals[24],
                "ir_black": vals[25],
                "bstate_l": WHEEL_BRAKE_NAMES.get(vals[26], str(vals[26])),
                "bstate_r": WHEEL_BRAKE_NAMES.get(vals[27], str(vals[27])),
                "encoder_ok": int(bool(flags & 1)),
                "recovering": int(bool(flags & 2)),
                "motor_braking": int(bool(flags & 4)),
                "ir_state": (flags >> 3) & 0x7,
                "state": vals[29],
                "reason": vals[30],
                "brake_cfg": BRAKE_MODE_NAMES.get(vals[31], str(vals[31])),
            }
        )
    rows.sort(key=lambda r: int(r["seq"]))
    return rows


def decode_summary(raw: bytes) -> Dict[str, object]:
    v = struct.unpack_from(SUMMARY_FMT, raw, 0)
    return {
        "run_elapsed_ms": v[0],
        "travel_mm": round(v[1], 1),
        "lap_count": v[2],
        "lap_length_mm": v[3],
        "last_lap_ms": v[4],
        "best_lap_ms": v[5],
        "lap_start_ms": v[6],
        "segment_ms": list(v[7:15]),
        "peak_speed_l_mm_s": round(v[15], 1),
        "peak_speed_r_mm_s": round(v[16], 1),
        "max_overspeed_l_mm_s": round(v[17], 1),
        "max_overspeed_r_mm_s": round(v[18], 1),
        "pwm_sat_ms_l": v[19],
        "pwm_sat_ms_r": v[20],
        "dyn_brake_ms_l": v[21],
        "dyn_brake_ms_r": v[22],
        "rev_brake_ms_l": v[23],
        "rev_brake_ms_r": v[24],
        "decel_start_ms": v[25],
        "decel_settled_ms": v[26],
        "decel_start_mm": round(v[27], 1),
        "decel_distance_mm": round(v[28], 1),
        "active_drive_mode": DRIVE_MODE_NAMES.get(v[29], str(v[29])),
        "active_brake_mode": BRAKE_MODE_NAMES.get(v[30], str(v[30])),
        "active_step_case": STEP_CASE_NAMES.get(v[31], str(v[31])),
        "final_state": v[32],
        "final_reason": v[33],
    }


def decode_fault_snapshot(raw: bytes) -> Dict[str, object]:
    v = struct.unpack_from(FAULT_FMT, raw, 0)
    flags = v[13]
    return {
        "event_type": FAULT_EVENT_NAMES.get(v[6], str(v[6])),
        "event_ms": v[0],
        "state": CAR_STATE_NAMES.get(v[7], str(v[7])),
        "reason": CAR_REASON_NAMES.get(v[8], str(v[8])),
        "range_state": RANGE_STATE_NAMES.get(v[9], str(v[9])),
        "range_distance_mm": v[3],
        "range_pulse_us": v[1],
        "range_sequence": v[2],
        "range_angle_deg": v[4],
        "stop_distance_mm": v[5],
        "ir_state": IR_STATE_NAMES.get(v[10], str(v[10])),
        "ir_raw": f"0x{v[11]:02x} ({v[11]:08b})",
        "ir_black": f"0x{v[12]:02x} ({v[12]:08b})",
        "flags": (
            f"timing={int(bool(flags & 1))} range_ok={int(bool(flags & 2))} "
            f"ir_ok={int(bool(flags & 4))} prep_ok={int(bool(flags & 8))} "
            f"run_en={int(bool(flags & 16))} servo={int(bool(flags & 32))} enc_ok={int(bool(flags & 64))}"
        ),
    }


def print_trace_metrics(rows: List[Dict[str, object]]) -> None:
    if not rows:
        print("No trace samples captured.")
        return
    print(f"Captured {len(rows)} samples (t={rows[0]['elapsed_ms']}..{rows[-1]['elapsed_ms']} ms)")
    max_l = max(int(r["raw_l"]) for r in rows)
    max_r = max(int(r["raw_r"]) for r in rows)
    min_i_l = min(float(r["i_l"]) for r in rows)
    max_i_l = max(float(r["i_l"]) for r in rows)
    min_i_r = min(float(r["i_r"]) for r in rows)
    max_i_r = max(float(r["i_r"]) for r in rows)
    print(f"  Peak raw speed: L={max_l} mm/s, R={max_r} mm/s")
    print(f"  Integral range: L=[{min_i_l:.1f}, {max_i_l:.1f}]%, R=[{min_i_r:.1f}, {max_i_r:.1f}]%")


def cmd_symbols(args: argparse.Namespace) -> None:
    syms = load_symbols(args.elf, args.nm)
    interesting = [
        "speed_trace",
        "speed_trace_count",
        "telemetry_summary",
        "fault_snapshot",
        "runtime_drive_mode_request",
        "speed_brake_mode_request",
        "step_test_case_request",
        "step_test_high_mm_s",
        "step_test_mid_mm_s",
        "step_test_low_mm_s",
        "speed_trace_period_request_ms",
        "lap_length_mm_request",
        "runtime_speed_profile",
        "status",
    ]
    for name in interesting:
        if name in syms:
            addr, size = syms[name]
            print(f"{name:32s}  0x{addr:08X}  ({size} B)")
        else:
            print(f"{name:32s}  <not found>")


def cmd_configure(args: argparse.Namespace) -> None:
    syms = load_symbols(args.elf, args.nm)
    updates = []
    if args.drive_mode is not None:
        swd_write_u32(args.cli, syms["runtime_drive_mode_request"][0], args.drive_mode)
        updates.append(f"drive_mode={DRIVE_MODE_NAMES.get(args.drive_mode, args.drive_mode)}")
    if args.brake_mode is not None:
        swd_write_u32(args.cli, syms["speed_brake_mode_request"][0], args.brake_mode)
        updates.append(f"brake_mode={BRAKE_MODE_NAMES.get(args.brake_mode, args.brake_mode)}")
    if args.step_case is not None:
        swd_write_u32(args.cli, syms["step_test_case_request"][0], args.step_case)
        updates.append(f"step_case={STEP_CASE_NAMES.get(args.step_case, args.step_case)}")
    if args.high_mm_s is not None:
        swd_write_f32(args.cli, syms["step_test_high_mm_s"][0], args.high_mm_s)
        updates.append(f"high={args.high_mm_s:.0f}")
    if args.mid_mm_s is not None:
        swd_write_f32(args.cli, syms["step_test_mid_mm_s"][0], args.mid_mm_s)
        updates.append(f"mid={args.mid_mm_s:.0f}")
    if args.low_mm_s is not None:
        swd_write_f32(args.cli, syms["step_test_low_mm_s"][0], args.low_mm_s)
        updates.append(f"low={args.low_mm_s:.0f}")
    if args.trace_period_ms is not None:
        swd_write_u32(args.cli, syms["speed_trace_period_request_ms"][0], args.trace_period_ms)
        updates.append(f"trace_period_ms={args.trace_period_ms}")
    if args.lap_length_mm is not None:
        swd_write_u32(args.cli, syms["lap_length_mm_request"][0], args.lap_length_mm)
        updates.append(f"lap_length_mm={args.lap_length_mm}")
    print("Configured RAM over SWD HOTPLUG:", ", ".join(updates) if updates else "(no changes)")


def cmd_dump(args: argparse.Namespace) -> None:
    syms = load_symbols(args.elf, args.nm)
    sum_addr, sum_size = syms["telemetry_summary"]
    tr_addr, tr_size = syms["speed_trace"]
    if sum_size == 0:
        sum_size = SUMMARY_SIZE
    if tr_size == 0:
        tr_size = TRACE_CAPACITY * TRACE_SIZE

    raw_sum = swd_read_bytes(args.cli, sum_addr, sum_size)
    summary = decode_summary(raw_sum)
    print("=== Telemetry Summary ===")
    for k, val in summary.items():
        print(f"  {k}: {val}")

    if "fault_snapshot" in syms:
        f_addr, f_size = syms["fault_snapshot"]
        raw_flt = swd_read_bytes(args.cli, f_addr, f_size or FAULT_SIZE)
        flt = decode_fault_snapshot(raw_flt)
        print("=== First Fault / Stop Snapshot ===")
        for k, val in flt.items():
            print(f"  {k}: {val}")

    if "ultrasonic_diag" in syms:
        u_addr, u_size = syms["ultrasonic_diag"]
        raw_u = swd_read_bytes(args.cli, u_addr, u_size or 28)
        u = struct.unpack_from("<7I", raw_u, 0)
        print("=== Ultrasonic Diagnostics ===")
        print(
            f"  valid={u[0]} no_echo={u[1]} timeout={u[2]} stuck_high={u[3]} "
            f"cap_bad={u[4]} bad_width={u[5]} last_bad_pulse_us={u[6]}"
        )

    raw_tr = swd_read_bytes(args.cli, tr_addr, tr_size)
    rows = decode_trace(raw_tr)
    print_trace_metrics(rows)

    if args.out and rows:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"Saved CSV -> {args.out}")


def main() -> int:
    parser = argparse.ArgumentParser(description="SmartCar non-halting SWD telemetry & test tool")
    parser.add_argument("--elf", type=pathlib.Path, default=DEFAULT_ELF)
    parser.add_argument("--nm", type=pathlib.Path, default=DEFAULT_NM)
    parser.add_argument("--cli", type=pathlib.Path, default=DEFAULT_CLI)
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("symbols", help="Print RAM addresses of telemetry and test control symbols")

    p_cfg = sub.add_parser("configure", help="Write test mode / brake mode into RAM while in CAR_IDLE")
    p_cfg.add_argument("--drive-mode", type=int, choices=[0, 1, 2, 3, 4], help="0=OPEN,1=SPEED_PI,2=CAL,3=STRAIGHT,4=STEP")
    p_cfg.add_argument("--brake-mode", type=int, choices=[0, 1, 2, 3], help="0=A_COAST,1=B1_DYN,2=B2_SLOW,3=C_REV")
    p_cfg.add_argument("--step-case", type=int, choices=[1, 2, 3, 4, 5, 6], help="1=ACCEL,2=HI->MID,3=HI->LOW,4=DIFF,5=SINGLE_BRK,6=DECEL")
    p_cfg.add_argument("--high-mm-s", type=float)
    p_cfg.add_argument("--mid-mm-s", type=float)
    p_cfg.add_argument("--low-mm-s", type=float)
    p_cfg.add_argument("--trace-period-ms", type=int)
    p_cfg.add_argument("--lap-length-mm", type=int)

    p_dump = sub.add_parser("dump", help="Non-halting read of telemetry_summary and speed_trace ring buffer")
    p_dump.add_argument("--out", type=pathlib.Path, help="Output CSV path")

    args = parser.parse_args()
    if args.cmd == "symbols":
        cmd_symbols(args)
    elif args.cmd == "configure":
        cmd_configure(args)
    elif args.cmd == "dump":
        cmd_dump(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
