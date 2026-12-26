#!/usr/bin/env python3
"""Zero-dependency Windows serial reader for CoursePS2_TrotV24 telemetry.

Uses Win32 serial APIs via ctypes (no pyserial required). Supports passive
listening, $PING# / $STAT# polling, STM32 ROM BootLoader (0x1F) detection,
and optional CH340 DTR/RTS reset pulse to exit ISP mode and start user firmware.
"""
from __future__ import annotations

import argparse
import ctypes
from ctypes import wintypes
import sys
import time

# Win32 constants
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = wintypes.HANDLE(-1).value
PURGE_RXCLEAR = 0x0008
PURGE_TXCLEAR = 0x0004
SETDTR = 5
CLRDTR = 6
SETRTS = 3
CLRRTS = 4
NOPARITY = 0
ONESTOPBIT = 0

SERVO_INFO = [
    ("M01", "FL 左前", "Roll 侧摆", "J1", "PA0", 1, 1500, 1271, 1643),
    ("M02", "FL 左前", "Hip  大腿", "J5", "PB4", -1, 1399, 1294, 1618),
    ("M03", "FL 左前", "Knee 小腿", "J9", "PA15", 1, 1557, 1411, 1826),
    ("M04", "FR 右前", "Roll 侧摆", "J6", "PB5", 1, 1444, 1301, 1673),
    ("M05", "FR 右前", "Hip  大腿", "J10", "PB3", 1, 1712, 1493, 1817),
    ("M06", "FR 右前", "Knee 小腿", "J2", "PA1", -1, 1475, 1205, 1621),
    ("M07", "HL 左后", "Roll 侧摆", "J13", "PB6", -1, 1611, 1414, 1774),
    ("M08", "HL 左后", "Hip  大腿", "J17", "PC6", -1, 1501, 1395, 1696),
    ("M09", "HL 左后", "Knee 小腿", "J21", "PA8", 1, 1473, 1267, 1689),
    ("M10", "HR 右后", "Roll 侧摆", "J18", "PC7", -1, 1611, 1461, 1796),
    ("M11", "HR 右后", "Hip  大腿", "J22", "PB14", 1, 1580, 1379, 1698),
    ("M12", "HR 右后", "Knee 小腿", "J14", "PB7", -1, 1533, 1284, 1765),
]
PHASE_NAMES = ["IDLE", "CENTER", "READY", "RUN", "RETURNING", "ADJUSTING", "CALIBRATING"]
DIR_NAMES = ["-", "Walk前", "Walk后", "Walk左", "Walk右", "L1前Trot", "L1后Trot", "Trot左转", "Trot右转", "R1慢Trot", "自检"]
YAW_DEFAULT = 18
S22_MIN_US = 1337
S22_FLOOR = 1343


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fBits", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


k32 = ctypes.windll.kernel32
k32.CreateFileW.restype = wintypes.HANDLE
k32.CreateFileW.argtypes = [
    wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, wintypes.LPVOID,
    wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
]
k32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
k32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
k32.EscapeCommFunction.argtypes = [wintypes.HANDLE, wintypes.DWORD]
k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
k32.ReadFile.argtypes = [wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID]
k32.WriteFile.argtypes = [wintypes.HANDLE, wintypes.LPCVOID, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID]
k32.CloseHandle.argtypes = [wintypes.HANDLE]


class WinSerial:
    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        dev = port if port.startswith("\\\\.\\") else f"\\\\.\\{port}"
        h = k32.CreateFileW(dev, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
        if h == INVALID_HANDLE_VALUE or not h:
            err = k32.GetLastError()
            raise OSError(f"无法打开串口 {port} (Win32 error={err})")
        self.handle = h
        try:
            dcb = DCB()
            dcb.DCBlength = ctypes.sizeof(DCB)
            if not k32.GetCommState(h, ctypes.byref(dcb)):
                raise OSError("GetCommState 失败")
            dcb.BaudRate = baud
            dcb.ByteSize = 8
            dcb.Parity = NOPARITY
            dcb.StopBits = ONESTOPBIT
            # fBinary=1, clear fDtrControl (bits 4-5) and fRtsControl (bits 12-13)
            dcb.fBits = (dcb.fBits & ~((3 << 4) | (3 << 12))) | 0x0001
            if not k32.SetCommState(h, ctypes.byref(dcb)):
                raise OSError("SetCommState 失败")
            timeouts = COMMTIMEOUTS(
                ReadIntervalTimeout=20,
                ReadTotalTimeoutMultiplier=0,
                ReadTotalTimeoutConstant=100,
                WriteTotalTimeoutMultiplier=0,
                WriteTotalTimeoutConstant=500,
            )
            k32.SetCommTimeouts(h, ctypes.byref(timeouts))
            self.set_lines(dtr=False, rts=False)
            self.purge()
        except Exception:
            self.close()
            raise

    def set_lines(self, dtr: bool, rts: bool):
        k32.EscapeCommFunction(self.handle, SETDTR if dtr else CLRDTR)
        k32.EscapeCommFunction(self.handle, SETRTS if rts else CLRRTS)

    def purge(self):
        k32.PurgeComm(self.handle, PURGE_RXCLEAR | PURGE_TXCLEAR)

    def write(self, data: bytes) -> int:
        written = wintypes.DWORD(0)
        ok = k32.WriteFile(self.handle, data, len(data), ctypes.byref(written), None)
        if not ok:
            raise OSError(f"WriteFile 失败 (Win32 error={k32.GetLastError()})")
        return written.value

    def read(self, max_bytes: int = 1024) -> bytes:
        buf = ctypes.create_string_buffer(max_bytes)
        read_n = wintypes.DWORD(0)
        ok = k32.ReadFile(self.handle, buf, max_bytes, ctypes.byref(read_n), None)
        if not ok:
            raise OSError(f"ReadFile 失败 (Win32 error={k32.GetLastError()})")
        return buf.raw[:read_n.value]

    def close(self):
        if getattr(self, "handle", None):
            k32.CloseHandle(self.handle)
            self.handle = None


def parse_dog_line(line: str) -> dict | None:
    idx = line.find("@DOG,")
    if idx < 0:
        return None
    parts = line[idx + 5:].strip().split(",")
    if len(parts) < 59:
        return None
    try:
        nums = [int(p, 10) for p in parts[:59]]
    except ValueError:
        return None
    key = 0
    if len(parts) >= 60 and parts[59]:
        try:
            key = int(parts[59], 16)
        except ValueError:
            key = 0
    speed_pct = 100
    amp_pct = 100
    drive_mode = 0
    body_height_mm = 0
    cfg_nv_next = 0
    if len(parts) >= 62:
        try:
            speed_pct = int(parts[60], 10)
            amp_pct = int(parts[61], 10)
        except ValueError:
            pass
    if len(parts) >= 65:
        try:
            drive_mode = int(parts[62], 10)
            body_height_mm = int(parts[63], 10)
            cfg_nv_next = int(parts[64], 10)
        except ValueError:
            pass
    return {
        "frame": nums[0],
        "fault": nums[1],
        "mask": nums[2],
        "phase": nums[3],
        "dir": nums[4],
        "pos": nums[5],
        "yaw_delta": nums[6],
        "fine_step": nums[7],
        "cal_leg": nums[8],
        "nv_next": nums[9],
        "total": nums[10],
        "next_us": nums[11:23],
        "xyz_mm": nums[23:35],
        "saved_mm": nums[35:47],
        "joint_trim": nums[47:59],
        "key": key,
        "speed_pct": speed_pct,
        "amp_pct": amp_pct,
        "drive_mode": drive_mode,
        "body_height_mm": body_height_mm,
        "cfg_nv_next": cfg_nv_next,
    }


def decode_ps2_key(key: int) -> str:
    if not key:
        return "无按键"
    bits = [
        (0x0001, "SELECT"), (0x0008, "START"),
        (0x0100, "L2"), (0x0200, "R2"), (0x0400, "L1"), (0x0800, "R1"),
        (0x0010, "↑"), (0x0040, "↓"), (0x0080, "←"), (0x0020, "→"),
        (0x1000, "△"), (0x2000, "○"), (0x4000, "×"), (0x8000, "□"),
    ]
    names = [name for mask, name in bits if key & mask]
    combo = {
        0x0410: "前进Trot", 0x0440: "后退Trot", 0x0810: "慢速Trot",
        0x0480: "左转Trot", 0x0420: "右转Trot",
        0x0401: "切换行走/奔跑", 0x0300: "架空自检",
    }.get(key)
    label = " + ".join(names) if names else f"0x{key:04X}"
    return f"{label} ({combo})" if combo else label


def print_status(pkt: dict, raw_line: str):
    p_name = PHASE_NAMES[pkt["phase"]] if 0 <= pkt["phase"] < len(PHASE_NAMES) else str(pkt["phase"])
    d_name = DIR_NAMES[pkt["dir"]] if 0 <= pkt["dir"] < len(DIR_NAMES) else f"D{pkt['dir']}"
    yaw_step = YAW_DEFAULT + pkt["yaw_delta"]
    sum_us = sum(pkt["next_us"])
    margin = 19500 - sum_us
    print("=" * 94)
    print("CoursePS2_TrotV24 实时舵机状态（来自串口 @DOG 遥测）")
    print(f"FRAME: {pkt['frame']} | PHASE: {p_name} ({pkt['phase']}) | DIR: {d_name} ({pkt['dir']}) | POS: {pkt['pos']}")
    print(f"MASK: 0x{pkt['mask']:03X} | FAULT: {pkt['fault']} | ΣPWM: {sum_us} / 19500 μs (余量 {margin} μs)")
    print(f"MODE: {['WALK','RUN','POSTURE'][pkt['drive_mode']] if 0 <= pkt['drive_mode'] <= 2 else pkt['drive_mode']} | "
          f"H: {pkt['body_height_mm']:+d}mm | SPD: {pkt['speed_pct']}% | AMP: {pkt['amp_pct']}% | "
          f"YAW: {yaw_step * 0.5:+.1f}° (delta={pkt['yaw_delta']:+d}) | RH FINE: {pkt['fine_step']:+d}")
    print(f"CAL_LEG: {pkt['cal_leg']} | XYZ_NV: {pkt['nv_next']}/1024 | CFG_NV: {pkt['cfg_nv_next']}/64 | PS2 KEY: {decode_ps2_key(pkt['key'])} [0x{pkt['key']:04X}]")
    print("-" * 94)
    print(f"{'通道':<4} {'腿':<8} {'关节':<10} {'端口':<4} {'引脚':<5} {'脉宽(μs)':>8} {'Δ中位(°)':>8} {'安全窗':<13} {'trim':>5} {'xyz':>4} {'saved':>5} {'状态'}")
    print("-" * 94)
    for i, (m, leg, joint, port, pin, sign, mid, lo, hi) in enumerate(SERVO_INFO):
        u = pkt["next_us"][i]
        ang = (u - mid) * sign * 0.09
        tr = pkt["joint_trim"][i]
        xm = pkt["xyz_mm"][i]
        sm = pkt["saved_mm"][i]
        if u < lo or u > hi or (i == 10 and u < S22_MIN_US):
            st = "LIMIT"
        elif u - lo <= 8 or hi - u <= 8 or (i == 10 and u < S22_FLOOR):
            st = "WARN"
        else:
            st = "OK"
        print(f"{m:<4} {leg:<8} {joint:<10} {port:<4} {pin:<5} {u:>8} {ang:>+8.1f} [{lo},{hi}] {tr:>+5} {xm:>+4} {sm:>+5} {st}")
    print("=" * 94)
    print(f"原始帧: {raw_line}")


def collect_and_probe(ser: WinSerial, wait_sec: float, send_probe: bool = True) -> tuple[bytes, list[tuple[dict, str]], list[str]]:
    raw = bytearray()
    frames: list[tuple[dict, str]] = []
    other_lines: list[str] = []
    text_buf = ""
    t0 = time.monotonic()
    sent_probe = False
    if send_probe:
        ser.write(b"$PING#$STAT#")
        sent_probe = True
    while time.monotonic() - t0 < wait_sec:
        chunk = ser.read(512)
        if chunk:
            raw.extend(chunk)
            text_buf += chunk.decode("ascii", errors="ignore")
            while "\n" in text_buf:
                ln, text_buf = text_buf.split("\n", 1)
                ln = ln.strip()
                if not ln:
                    continue
                pkt = parse_dog_line(ln)
                if pkt:
                    frames.append((pkt, ln))
                    return bytes(raw), frames, other_lines
                other_lines.append(ln)
        if not sent_probe and time.monotonic() - t0 >= 0.4:
            ser.write(b"$PING#$STAT#")
            sent_probe = True
    return bytes(raw), frames, other_lines


def try_exit_isp(ser: WinSerial, wait_boot: float = 1.6) -> list[tuple[str, bytes, list[tuple[dict, str]], list[str]]]:
    """Attempt standard CH340 DTR/RTS normal-boot reset sequences.

    Note: Both sequences ensure BOOT0 is low when NRST releases, leaving the
    MCU in IDLE (mask=0, zero PWM) until START is pressed.
    """
    sequences = [
        (
            "策略A (经典 FlyMcu 反相: RTS=False 令 BOOT0=0, DTR 脉冲复位)",
            [(True, False, 0.08), (False, False, 0.08), (True, False, wait_boot)],
        ),
        (
            "策略B (释放态: DTR=False, RTS=False 后等待启动)",
            [(False, True, 0.08), (False, False, wait_boot)],
        ),
        (
            "策略C (DTR=True, RTS=True 稳态测试)",
            [(True, True, wait_boot)],
        ),
    ]
    results = []
    for label, steps in sequences:
        print(f"[INFO] 尝试退出 ISP: {label}")
        ser.purge()
        for dtr, rts, dur in steps:
            ser.set_lines(dtr=dtr, rts=rts)
            time.sleep(dur)
        # Re-read passive boot + active probe
        raw, frames, others = collect_and_probe(ser, wait_sec=1.2, send_probe=True)
        results.append((label, raw, frames, others))
        if frames:
            break
    return results


def main():
    parser = argparse.ArgumentParser(description="读取 CoursePS2_TrotV24 实时舵机状态 (零依赖 Win32 串口)")
    parser.add_argument("--port", default="COM7", help="串口名，默认 COM7")
    parser.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    parser.add_argument("--timeout", type=float, default=2.2, help="初始探测等待秒数")
    parser.add_argument("--exit-isp", action="store_true", help="检测到 0x1F BootLoader 时尝试 CH340 DTR/RTS 复位退出")
    args = parser.parse_args()

    print(f"[INFO] 正在打开 {args.port} ({args.baud} 8N1, DTR=0, RTS=0)...")
    try:
        ser = WinSerial(args.port, args.baud)
    except OSError as exc:
        print(f"[ERR] {exc}")
        sys.exit(2)

    try:
        raw, frames, others = collect_and_probe(ser, wait_sec=args.timeout, send_probe=True)
        if frames:
            pkt, ln = frames[-1]
            print_status(pkt, ln)
            return

        print(f"[DIAG] 初始探测收到 {len(raw)} 字节: {raw.hex(' ').upper() if raw else '(无数据)'}")
        if others:
            print(f"[DIAG] 文本响应: {others}")

        if b"\x1f" in raw:
            print("[WARN] 收到 0x1F (STM32 ROM BootLoader NACK)：MCU 当前处于 ISP 下载模式，未运行用户固件！")

        if args.exit_isp and (b"\x1f" in raw or not raw):
            results = try_exit_isp(ser)
            for label, r_raw, r_frames, r_others in results:
                print(f"[DIAG] {label} -> {len(r_raw)} 字节: {r_raw.hex(' ').upper() if r_raw else '(无数据)'}")
                if r_others:
                    print(f"[DIAG]   文本响应: {r_others}")
                if r_frames:
                    pkt, ln = r_frames[-1]
                    print_status(pkt, ln)
                    return

        print()
        print("[CONCLUSION] 未收到有效 @DOG 遥测帧。可能原因：")
        if b"\x1f" in raw:
            print("  1. MCU 仍停留在 STM32 BootLoader (ISP) 模式（请检查板载 BOOT0 跳线或按板载 RESET 键）。")
        print("  2. 控制板内烧录的仍是原版 V24 固件（ENABLE_WEB_TELEMETRY=0，无串口遥测输出）。")
        print("  3. 请在断开舵机动力电源的前提下，用 FlyMcu 烧录新的遥测固件 CoursePS2_TrotV24_Telemetry.hex（切勿勾选整片擦除）。")
        sys.exit(1)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
