#!/usr/bin/env python3
"""
CubeMars Motor UART Debugger

Script-based: edit the run() function at the bottom to define your test sequence.
The RX thread prints every received byte — valid packets are decoded, anything
else is hex-dumped with a [???] tag.

Usage:
    python cubemars_debug.py                     # uses PORT / VERSION below
    python cubemars_debug.py /dev/ttyUSB0 v2
    python cubemars_debug.py /dev/ttyUSB0 v3 --verbose
"""

import argparse
import math
import struct
import sys
import threading
import time
from datetime import datetime
from typing import Optional

import serial
import serial.tools.list_ports

# ── Configuration (edit these or pass as CLI args) ───────────────────────────

PORT    = '/dev/ttyACM0'
VERSION = 'v2'   # 'v2' or 'v3'
BAUD    = 921600

# ── Constants ────────────────────────────────────────────────────────────────

RAD_TO_ERPM = 192.3 * 60 / 2 / math.pi

FAULT_NAMES = [
    "NONE", "OVER_VOLTAGE", "UNDER_VOLTAGE", "DRV", "ABS_OVER_CURRENT",
    "OVER_TEMP_FET", "OVER_TEMP_MOTOR", "GATE_DRIVER_OVER_VOLTAGE",
    "GATE_DRIVER_UNDER_VOLTAGE", "MCU_UNDER_VOLTAGE", "BOOTING_FROM_WATCHDOG_RESET",
    "ENCODER_SPI", "ENCODER_SINCOS_BELOW_MIN_AMPLITUDE",
    "ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE", "FLASH_CORRUPTION",
    "HIGH_OFFSET_CURRENT_SENSOR_1", "HIGH_OFFSET_CURRENT_SENSOR_2",
    "HIGH_OFFSET_CURRENT_SENSOR_3", "UNBALANCED_CURRENTS",
]


# ── CRC-16/CCITT (polynomial 0x1021) ────────────────────────────────────────

def _build_nibble_table() -> list:
    """16-entry nibble table matching v2 firmware CRC implementation."""
    poly = 0x1021
    table = []
    for n in range(16):
        crc = n << 12
        for _ in range(4):
            crc = (((crc << 1) ^ poly) if (crc & 0x8000) else (crc << 1)) & 0xFFFF
        table.append(crc)
    return table


def _build_byte_table() -> list:
    """256-entry byte table for CRC-16/CCITT, used by v3 firmware."""
    poly = 0x1021
    table = []
    for b in range(256):
        crc = b << 8
        for _ in range(8):
            crc = (((crc << 1) ^ poly) if (crc & 0x8000) else (crc << 1)) & 0xFFFF
        table.append(crc)
    return table


_NIB_TAB  = _build_nibble_table()
_BYTE_TAB = _build_byte_table()


def crc16_v2(data: bytes) -> int:
    """Nibble-based CRC matching v2 firmware (two nibble ops per byte)."""
    crc = 0
    for b in data:
        crc = _NIB_TAB[((crc >> 12) ^ (b >> 4)) & 0x0F] ^ ((crc << 4) & 0xFFFF)
        crc = _NIB_TAB[((crc >> 12) ^ (b & 0x0F)) & 0x0F] ^ ((crc << 4) & 0xFFFF)
    return crc


def crc16_v3(data: bytes) -> int:
    """Byte-based CRC-16/CCITT matching v3 firmware intent."""
    crc = 0
    for b in data:
        crc = ((crc << 8) ^ _BYTE_TAB[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc


# ── Packet builders ──────────────────────────────────────────────────────────

def build_v2(cmd: int, value_bytes: bytes = b'') -> bytes:
    """[0x02][len][cmd][value...][CRC_H][CRC_L][0x03]"""
    payload = bytes([cmd]) + value_bytes
    crc = crc16_v2(payload)
    return bytes([0x02, len(payload)]) + payload + bytes([crc >> 8, crc & 0xFF, 0x03])


def build_v3(cmd: int, payload: bytes = b'') -> bytes:
    """[0xAA][data_len][cmd][payload...][CRC_H][CRC_L][0xBB]
    data_len = 1 (cmd) + len(payload).
    CRC covers [cmd][payload...] only — NOT the data_len byte.
    Verified against manual: GET_VALUES AA 01 45 18 61 BB,
                             SET_DUTY 20% AA 05 46 00 00 4E 20 D6 4C BB.
    """
    data = bytes([cmd]) + payload
    crc = crc16_v3(data)
    return bytes([0xAA, len(data)]) + data + bytes([crc >> 8, crc & 0xFF, 0xBB])


# ── Response parsers ─────────────────────────────────────────────────────────

def parse_v2_get_values(pkt: bytes) -> Optional[dict]:
    """Parse COMM_GET_VALUES (0x04) response.
    pkt is the full raw packet (starts with 0x02), expected length 78 bytes.

    Payload byte offsets (from pkt[0] = 0x02):
      [2]      cmd = 0x04
      [3:5]    temp_fet       int16  /10      °C
      [5:7]    temp_motor     int16  /10      °C
      [7:11]   motor_current  int32  /100     A
      [11:15]  input_current  int32  /100     A
      [23:25]  duty_cycle     int16  /1000
      [25:29]  rpm            int32           ERPM
      [29:31]  voltage        int16  /10      V
      [47:51]  tachometer     int32
      [51:55]  tachometer_abs int32
      [55]     fault_code     uint8
      [56:60]  position       int32  /1e6     deg
    """
    if len(pkt) < 78 or pkt[0] != 0x02 or pkt[2] != 0x04:
        return None
    try:
        fault_raw = pkt[55]
        rpm       = struct.unpack_from('>i', pkt, 25)[0]
        pos_raw   = struct.unpack_from('>i', pkt, 56)[0]
        return {
            'temp_fet_C':      struct.unpack_from('>h', pkt, 3)[0]  / 10.0,
            'temp_motor_C':    struct.unpack_from('>h', pkt, 5)[0]  / 10.0,
            'motor_current_A': struct.unpack_from('>i', pkt, 7)[0]  / 100.0,
            'input_current_A': struct.unpack_from('>i', pkt, 11)[0] / 100.0,
            'duty_cycle':      struct.unpack_from('>h', pkt, 23)[0] / 1000.0,
            'rpm_erpm':        rpm,
            'speed_rad_s':     rpm / RAD_TO_ERPM,
            'voltage_V':       struct.unpack_from('>h', pkt, 29)[0] / 10.0,
            'tachometer':      struct.unpack_from('>i', pkt, 47)[0],
            'tachometer_abs':  struct.unpack_from('>i', pkt, 51)[0],
            'fault':           FAULT_NAMES[fault_raw] if fault_raw < len(FAULT_NAMES) else f"UNKNOWN({fault_raw})",
            'position_deg':    pos_raw / 1_000_000.0,
            'position_rad':    pos_raw / 1_000_000.0 * math.pi / 180.0,
        }
    except struct.error:
        return None


def parse_v2_rotor_pos(pkt: bytes) -> Optional[dict]:
    """Parse COMM_ROTOR_POSITION (0x16) response: int32/10000 deg.
    Frame: [0x02][0x05][0x16][pos_4B][CRC_H][CRC_L][0x03] = 10 bytes.
    """
    if len(pkt) < 10 or pkt[0] != 0x02 or pkt[2] != 0x16:
        return None
    try:
        pos_raw = struct.unpack_from('>i', pkt, 3)[0]
        return {
            'position_deg': pos_raw / 10000.0,
        }
    except struct.error:
        return None


def parse_v3_get_values(payload: bytes) -> Optional[dict]:
    """Parse COMM_GET_VALUES (0x45) response. payload[0]=cmd=0x45.
    Full data field is 73 bytes (data_len=0x49). Field offsets within payload:
      [1:3]   mos_temp        int16/10   °C
      [3:5]   motor_temp      int16/10   °C
      [5:9]   output_current  int32/100  A
      [9:13]  input_current   int32/100  A
      [13:17] id_current      int32/100  A
      [17:21] iq_current      int32/100  A
      [21:23] duty_cycle      int16/1000
      [23:27] motor_speed     int32      ERPM
      [27:29] input_voltage   int16/10   V
      [29:53] reserved        24 bytes
      [53]    status_code     uint8
      [54:58] position        float32    deg (NaN when outer loop disabled)
    """
    if len(payload) < 58 or payload[0] != 0x45:
        return None
    try:
        rpm       = struct.unpack_from('>i', payload, 23)[0]
        pos_float = struct.unpack_from('>f', payload, 54)[0]
        return {
            'temp_fet_C':       struct.unpack_from('>h', payload, 1)[0]  / 10.0,
            'temp_motor_C':     struct.unpack_from('>h', payload, 3)[0]  / 10.0,
            'output_current_A': struct.unpack_from('>i', payload, 5)[0]  / 100.0,
            'input_current_A':  struct.unpack_from('>i', payload, 9)[0]  / 100.0,
            'duty_cycle':       struct.unpack_from('>h', payload, 21)[0] / 1000.0,
            'rpm_erpm':         rpm,
            'speed_rad_s':      rpm / RAD_TO_ERPM,
            'voltage_V':        struct.unpack_from('>h', payload, 27)[0] / 10.0,
            'status_code':      payload[53],
            'position_deg':     pos_float,
            'position_rad':     (pos_float * math.pi / 180.0
                                 if not math.isnan(pos_float) else float('nan')),
        }
    except struct.error:
        return None


def parse_v3_rotor_pos(payload: bytes) -> Optional[dict]:
    """Parse COMM_ROTOR_POSITION (0x57) response.
    payload[0]=cmd=0x57, payload[1:5]=position as float32 (degrees).
    Sent in response to COMM_SET_DETECT (0x4C).
    """
    if len(payload) < 5 or payload[0] != 0x57:
        return None
    try:
        pos_deg = struct.unpack_from('>f', payload, 1)[0]
        return {
            'position_deg': pos_deg,
            'position_rad': (pos_deg * math.pi / 180.0
                             if not math.isnan(pos_deg) else float('nan')),
        }
    except struct.error:
        return None


# ── Output helpers ───────────────────────────────────────────────────────────

def _ts() -> str:
    return datetime.now().strftime('%H:%M:%S.%f')[:-3]


def _print_dict(tag: str, d: dict):
    print(f"[{_ts()}] {tag}")
    for k, v in d.items():
        print(f"            {k:<22}: {v}")


def _print_hex(tag: str, data: bytes):
    hex_str = data.hex(' ')
    print(f"[{_ts()}] {tag}  {len(data)}B: {hex_str}")


# ── Debugger ─────────────────────────────────────────────────────────────────

class CubeMarsDebugger:
    def __init__(self, port: str, version: str, baud: int = 921600, verbose: bool = False):
        self.port    = port
        self.version = version.lower()
        self.baud    = baud
        self.verbose = verbose
        self.ser: Optional[serial.Serial] = None
        self._rx_buf  = bytearray()
        self._running = False
        self._lock    = threading.Lock()

    def connect(self):
        self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
        self._running = True
        threading.Thread(target=self._reader, daemon=True).start()
        print(f"[{_ts()}] Connected  port={self.port}  baud={self.baud}  protocol={self.version.upper()}")

    def disconnect(self):
        self._running = False
        time.sleep(0.05)  # let reader thread flush last bytes
        if self.ser and self.ser.is_open:
            self.ser.close()
        print(f"[{_ts()}] Disconnected")

    def _reader(self):
        while self._running:
            try:
                chunk = self.ser.read(256)
                if chunk:
                    with self._lock:
                        self._rx_buf.extend(chunk)
                        self._drain()
            except serial.SerialException:
                break

    def _drain(self):
        buf = self._rx_buf
        i   = 0
        garbage = bytearray()

        if self.version == 'v2':
            while i < len(buf):
                if buf[i] != 0x02:
                    garbage.append(buf[i])
                    i += 1
                    continue

                # Need at least the length byte
                if i + 1 >= len(buf):
                    break

                plen  = buf[i + 1]
                total = plen + 5  # head(1)+len(1)+payload(plen)+crc(2)+tail(1)

                if i + total > len(buf):
                    break  # incomplete — wait for more bytes

                if buf[i + total - 1] != 0x03:
                    garbage.append(buf[i])
                    i += 1
                    continue

                payload  = bytes(buf[i + 2: i + 2 + plen])
                crc_recv = (buf[i + 2 + plen] << 8) | buf[i + 3 + plen]
                if crc_recv != crc16_v2(payload):
                    garbage.append(buf[i])
                    i += 1
                    continue

                if garbage:
                    _print_hex("[???]", bytes(garbage))
                    garbage = bytearray()

                pkt = bytes(buf[i: i + total])
                if self.verbose:
                    _print_hex("[RX raw]", pkt)
                self._dispatch_v2(pkt)
                i += total

        else:  # v3
            while i < len(buf):
                if buf[i] != 0xAA:
                    garbage.append(buf[i])
                    i += 1
                    continue

                if i + 2 > len(buf):
                    break

                data_len = buf[i + 1]
                total    = data_len + 5  # AA(1)+len(1)+data(data_len)+crc(2)+BB(1)

                if i + total > len(buf):
                    break

                if buf[i + total - 1] != 0xBB:
                    garbage.append(buf[i])
                    i += 1
                    continue

                crc_recv  = (buf[i + total - 3] << 8) | buf[i + total - 2]
                crc_input = bytes(buf[i + 2: i + 2 + data_len])  # [cmd, data...] — no length byte
                if crc_recv != crc16_v3(crc_input):
                    garbage.append(buf[i])
                    i += 1
                    continue

                if garbage:
                    _print_hex("[???]", bytes(garbage))
                    garbage = bytearray()

                payload = bytes(buf[i + 2: i + 2 + data_len])
                pkt     = bytes(buf[i: i + total])
                if self.verbose:
                    _print_hex("[RX raw]", pkt)
                self._dispatch_v3(payload)
                i += total

        if garbage:
            _print_hex("[???]", bytes(garbage))

        self._rx_buf = bytearray(buf[i:])

    def _dispatch_v2(self, pkt: bytes):
        cmd = pkt[2] if len(pkt) > 2 else 0

        vals = parse_v2_get_values(pkt)
        if vals is not None:
            _print_dict(f"[GET_VALUES  cmd=0x{cmd:02X}]", vals)
            return

        vals = parse_v2_rotor_pos(pkt)
        if vals is not None:
            _print_dict(f"[ROTOR_POS  cmd=0x{cmd:02X}]", vals)
            return

        _print_hex(f"[V2 cmd=0x{cmd:02X}]", pkt)

    def _dispatch_v3(self, payload: bytes):
        cmd = payload[0] if payload else 0

        vals = parse_v3_get_values(payload)
        if vals is not None:
            _print_dict(f"[GET_VALUES  cmd=0x{cmd:02X}]", vals)
            return

        vals = parse_v3_rotor_pos(payload)
        if vals is not None:
            _print_dict(f"[ROTOR_POS   cmd=0x{cmd:02X}]", vals)
            return

        _print_hex(f"[V3 cmd=0x{cmd:02X}]", payload)

    # ── TX helpers ───────────────────────────────────────────────────────────

    def _send(self, label: str, pkt: bytes):
        if self.verbose:
            _print_hex(f"[TX {label}]", pkt)
        else:
            print(f"[{_ts()}] TX {label}")
        self.ser.write(pkt)

    def get_values(self):
        # v3: GET_VALUES = 0x45, data_len=1 (cmd only, no payload)
        pkt = build_v2(0x04) if self.version == 'v2' else build_v3(0x45)
        self._send("GET_VALUES", pkt)

    def set_rpm(self, rad_s: float):
        erpm = int(rad_s * RAD_TO_ERPM)
        pkt  = (build_v2(0x08, struct.pack('>i', erpm))
                if self.version == 'v2' else build_v3(0x49, struct.pack('>i', erpm)))
        self._send(f"SET_RPM {rad_s:.3f} rad/s ({erpm} ERPM)", pkt)

    def set_erpm(self, erpm: int):
        pkt = (build_v2(0x08, struct.pack('>i', erpm))
               if self.version == 'v2' else build_v3(0x49, struct.pack('>i', erpm)))
        self._send(f"SET_RPM {erpm} ERPM", pkt)

    def set_duty(self, duty: float):
        val = int(duty * 100_000)
        pkt = (build_v2(0x05, struct.pack('>i', val))
               if self.version == 'v2' else build_v3(0x46, struct.pack('>i', val)))
        self._send(f"SET_DUTY {duty:.4f}", pkt)

    def set_current(self, amps: float):
        val = int(amps * 1000)  # mA
        pkt = (build_v2(0x06, struct.pack('>i', val))
               if self.version == 'v2' else build_v3(0x47, struct.pack('>i', val)))
        self._send(f"SET_CURRENT {amps:.3f} A", pkt)

    def set_brake_current(self, amps: float):
        val = int(amps * 1000)
        pkt = (build_v2(0x07, struct.pack('>i', val))
               if self.version == 'v2' else build_v3(0x48, struct.pack('>i', val)))
        self._send(f"SET_CURRENT_BRAKE {amps:.3f} A", pkt)

    def set_pos(self, deg: float):
        # v2: microdegrees (×1e6); v3: millidegrees (×1e3) per manual SET_POS example
        if self.version == 'v2':
            val = int(deg * 1_000_000)
            pkt = build_v2(0x09, struct.pack('>i', val))
        else:
            val = int(deg * 1_000_000)  # v3 SET_POS (0x4A) also uses microdegrees
            pkt = build_v3(0x4A, struct.pack('>i', val))
        self._send(f"SET_POS {deg:.3f} deg", pkt)

    def set_pos_spd(self, deg: float, speed_erpm: int = 5000, accel_erpm_s: int = 30000):
        """Position-velocity loop (v3 COMM_SET_POS_SPD=0x3C).
        pos in degrees (protocol unit = millidegrees, i.e. ×1000).
        speed in ERPM, accel in ERPM/s.
        Example from manual: 180° → AA 0D 3C 00 02 BF 20 00 00 13 88 00 00 75 30 18 1C BB
        """
        if self.version == 'v2':
            print("set_pos_spd is v3 only")
            return
        payload = struct.pack('>iii', int(deg * 1000), speed_erpm, accel_erpm_s)
        pkt = build_v3(0x3C, payload)
        self._send(f"SET_POS_SPD {deg:.1f}deg {speed_erpm}ERPM {accel_erpm_s}ERPM/s", pkt)

    def mit_control(self, pos_rad: float, vel_rad_s: float, torque_nm: float,
                    kp: float = 0.0, kd: float = 0.0):
        """MIT / force-control mode (v3 cmd=0x60, data_len=21).
        All values scaled ×1000 to int32 in the protocol.
        """
        if self.version == 'v2':
            print("mit_control is v3 only")
            return
        payload = struct.pack('>iiiii',
                              int(pos_rad * 1000), int(vel_rad_s * 1000),
                              int(torque_nm * 1000), int(kp * 1000), int(kd * 1000))
        pkt = build_v3(0x60, payload)
        self._send(
            f"MIT_CTRL pos={pos_rad:.3f}rad vel={vel_rad_s:.3f}rad/s "
            f"T={torque_nm:.3f}Nm kp={kp} kd={kd}",
            pkt,
        )

    def set_origin(self):
        # v3: COMM_SET_POS_ORIGIN = 0x40 (manual); v3 firmware wrongly used 0x95
        pkt = build_v2(0x5F) if self.version == 'v2' else build_v3(0x40)
        self._send("SET_POS_ORIGIN", pkt)

    def stop(self):
        pkt = (build_v2(0x06, struct.pack('>i', 0))
               if self.version == 'v2' else build_v3(0x47, struct.pack('>i', 0)))
        self._send("STOP (current=0)", pkt)

    def send_raw(self, data: bytes):
        _print_hex("[TX raw]", data)
        self.ser.write(data)

    def sleep(self, seconds: float):
        """Sleep while the RX thread continues printing."""
        time.sleep(seconds)


# ─────────────────────────────────────────────────────────────────────────────
# Edit run() to define your test sequence.
# ─────────────────────────────────────────────────────────────────────────────

def run(dbg: CubeMarsDebugger):
    # --- Example: request motor values, ramp RPM, then stop ---
    dbg.set_rpm(3.0)
    while True:
        dbg.get_values()
        dbg.set_rpm(8.0)
        time.sleep(0.5)


# ── Entry point ──────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(
        description="CubeMars UART Debugger — edit run() to define your test sequence",
    )
    ap.add_argument('port',    nargs='?', default=PORT,    help=f"Serial port (default: {PORT})")
    ap.add_argument('version', nargs='?', default=VERSION, choices=['v2', 'v3'],
                    help=f"Protocol version (default: {VERSION})")
    ap.add_argument('--baud',    '-b', type=int, default=BAUD, help=f"Baud rate (default: {BAUD})")
    ap.add_argument('--verbose', '-v', action='store_true',    help="Hex-dump every TX/RX packet")
    ap.add_argument('--list-ports', '-l', action='store_true', help="List serial ports and exit")
    args = ap.parse_args()

    if args.list_ports:
        ports = list(serial.tools.list_ports.comports())
        if ports:
            for p in ports:
                print(f"  {p.device:<20} {p.description}")
        else:
            print("No serial ports found.")
        return

    dbg = CubeMarsDebugger(args.port, args.version, args.baud, args.verbose)
    try:
        dbg.connect()
    except serial.SerialException as e:
        print(f"Cannot open {args.port}: {e}")
        sys.exit(1)

    try:
        run(dbg)
    except KeyboardInterrupt:
        pass
    finally:
        dbg.disconnect()


if __name__ == '__main__':
    main()
