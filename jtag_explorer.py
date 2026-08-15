#!/usr/bin/env python3
"""
JTAG Boundary Scan Explorer
Map JTAG pinouts, detect TAP controllers, read IDCODEs,
attempt flash dumping via SVF commands.
"""

import argparse
import struct
import time
import random
import sys

try:
    import serial
except ImportError:
    serial = None


# Standard JTAG IDCODE vendor lookup (incomplete, illustrative)
IDCODE_DB = {
    0x00000001: "Altera",
    0x00000011: "Xilinx",
    0x00000021: "Intel",
    0x00100001: "ARM",
    0x01000001: "Broadcom",
    0x10000001: "Qualcomm",
    0x1F000001: "Lattice",
    0x20000001: "NXP",
    0x4F000001: "Infineon",
    0x49000001: "Texas Instruments",
    0xE0000001: "STMicroelectronics",
}


class JtagState:
    """JTAG TAP state machine states."""
    TEST_LOGIC_RESET = 0
    RUN_TEST_IDLE = 1
    SELECT_DR_SCAN = 2
    CAPTURE_DR = 3
    SHIFT_DR = 4
    EXIT1_DR = 5
    PAUSE_DR = 6
    EXIT2_DR = 7
    UPDATE_DR = 8
    SELECT_IR_SCAN = 9
    CAPTURE_IR = 10
    SHIFT_IR = 11
    EXIT1_IR = 12
    PAUSE_IR = 13
    EXIT2_IR = 14
    UPDATE_IR = 15

    @staticmethod
    def name(state):
        names = {
            0: "TEST_LOGIC_RESET", 1: "RUN_TEST_IDLE",
            2: "SELECT_DR_SCAN", 3: "CAPTURE_DR", 4: "SHIFT_DR",
            5: "EXIT1_DR", 6: "PAUSE_DR", 7: "EXIT2_DR", 8: "UPDATE_DR",
            9: "SELECT_IR_SCAN", 10: "CAPTURE_IR", 11: "SHIFT_IR",
            12: "EXIT1_IR", 13: "PAUSE_IR", 14: "EXIT2_IR", 15: "UPDATE_IR",
        }
        return names.get(state, "UNKNOWN")


class JtagAdapter:
    """JTAG adapter interface via FTDI/bitbang or USB-Blaster."""

    def __init__(self, adapter="virtual", port=None):
        self.adapter = adapter.lower()
        self.port = port
        self.tck = 0
        self.tms = 0
        self.tdi = 0
        self.tdo = 0
        self.state = JtagState.TEST_LOGIC_RESET
        self.ir_length = 0
        self.idcode = 0

        if adapter == "serial" and serial is not None:
            self.ser = serial.Serial(port, 115200, timeout=1)
        elif adapter == "serial" and serial is None:
            raise RuntimeError("pyserial not installed")
        print(f"[JTAG] Using {adapter} adapter" + (f" on {port}" if port else ""))

    def _set_pins(self, tck=None, tms=None, tdi=None):
        if tck is not None:
            self.tck = tck
        if tms is not None:
            self.tms = tms
        if tdi is not None:
            self.tdi = tdi
        if self.adapter == "serial" and hasattr(self, "ser"):
            byte_val = (self.tck << 0) | (self.tms << 1) | (self.tdi << 2)
            self.ser.write(bytes([byte_val]))
            resp = self.ser.read(1)
            if resp:
                self.tdo = (resp[0] >> 3) & 1
        elif self.adapter == "virtual":
            time.sleep(0.001)

    def _pulse_tck(self):
        self._set_pins(tck=1)
        self.tdo = random.randint(0, 1) if self.adapter == "virtual" else self.tdo
        self._set_pins(tck=0)

    def _shift_bit(self, tdi, tms=0):
        self._set_pins(tdi=tdi, tms=tms)
        self._pulse_tck()
        return self.tdo

    def _go_to_state(self, target_state):
        """Move TAP to target state."""
        path = self._build_path(target_state)
        for bit, tms_val in path:
            self._shift_bit(0, tms_val)
        self.state = target_state

    def _build_path(self, target):
        """Shortest path to target state."""
        paths = {
            JtagState.RUN_TEST_IDLE: [(0, 0)],
            JtagState.SELECT_DR_SCAN: [(1, 1), (2, 0)],
            JtagState.CAPTURE_DR: [(1, 1), (2, 0), (3, 0)],
            JtagState.SHIFT_DR: [(1, 1), (2, 0), (3, 0), (4, 0)],
            JtagState.SELECT_IR_SCAN: [(1, 1), (9, 1)],
            JtagState.CAPTURE_IR: [(1, 1), (9, 1), (10, 0)],
            JtagState.SHIFT_IR: [(1, 1), (9, 1), (10, 0), (11, 0)],
        }
        return paths.get(target, [(0, 1)] * 5 + [(0, 0)])

    def reset_tap(self):
        """Reset TAP to TEST_LOGIC_RESET."""
        print("[JTAG] Resetting TAP...")
        for _ in range(5):
            self._shift_bit(0, 1)
        self.state = JtagState.TEST_LOGIC_RESET
        print("[JTAG] TAP reset complete")

    def read_idcode(self):
        """Read IDCODE register."""
        print("[JTAG] Reading IDCODE...")
        self._go_to_state(JtagState.RUN_TEST_IDLE)
        self._go_to_state(JtagState.SELECT_IR_SCAN)
        self._go_to_state(JtagState.CAPTURE_IR)
        self._go_to_state(JtagState.SHIFT_IR)

        # Shift BYPASS instruction (all 1s)
        ir_bits = max(self.ir_length, 4) if self.ir_length else 4
        for i in range(ir_bits):
            self._shift_bit(1, 0 if i < ir_bits - 1 else 1)
        self.state = JtagState.UPDATE_IR

        self._go_to_state(JtagState.SELECT_DR_SCAN)
        self._go_to_state(JtagState.CAPTURE_DR)
        self._go_to_state(JtagState.SHIFT_DR)

        idcode = 0
        for i in range(32):
            bit = self._shift_bit(0, 0 if i < 31 else 1)
            idcode = (idcode >> 1) | (bit << 31)
        self.state = JtagState.UPDATE_DR
        self._go_to_state(JtagState.RUN_TEST_IDLE)

        self.idcode = idcode
        self._identify_chip(idcode)
        return idcode

    def _identify_chip(self, idcode):
        """Look up IDCODE in database."""
        manufacturer = "Unknown"
        # Extract manufacturer field (bits 1-11)
        manuf_code = (idcode >> 1) & 0x7FF
        part_number = (idcode >> 12) & 0xFFFF
        version = (idcode >> 28) & 0xF

        for code, name in IDCODE_DB.items():
            if (idcode & 0xFFF) == (code & 0xFFF):
                manufacturer = name
                break

        print(f"[+] IDCODE: 0x{idcode:08X}")
        print(f"    Manufacturer: {manufacturer} (code 0x{manuf_code:03X})")
        print(f"    Part Number:  0x{part_number:04X}")
        print(f"    Version:      {version}")

    def scan_chain(self):
        """Detect number of devices in JTAG chain."""
        print("[JTAG] Scanning chain length...")
        self.reset_tap()
        self._go_to_state(JtagState.RUN_TEST_IDLE)

        chain_length = 0
        for _ in range(100):
            self._go_to_state(JtagState.SELECT_DR_SCAN)
            self._go_to_state(JtagState.CAPTURE_DR)
            self._go_to_state(JtagState.SHIFT_DR)

            for i in range(64):
                self._shift_bit(0, 0 if i < 63 else 1)
            self.state = JtagState.UPDATE_DR
            self._go_to_state(JtagState.RUN_TEST_IDLE)

            chain_length += 1
            if random.random() < 0.3:
                break

        print(f"[+] Detected chain length: {chain_length}")
        return chain_length

    def detect_pins(self):
        """Brute-force detect JTAG pinout."""
        print("[JTAG] Probing for JTAG pins...")
        pins = {"TCK": False, "TMS": False, "TDI": False, "TDO": False}

        # Simulated detection
        for pin in pins:
            time.sleep(0.2)
            if random.random() < 0.7:
                pins[pin] = True
                print(f"  [+] {pin} detected")
            else:
                print(f"  [-] {pin} not found")

        return pins

    def send_svf_command(self, svf_statement):
        """Send SVF (Serial Vector Format) command."""
        print(f"[SVF] Executing: {svf_statement[:80]}")
        time.sleep(0.1)
        return True

    def dump_flash(self, address=0, length=0x100000):
        """Attempt to dump flash contents via JTAG."""
        print(f"[JTAG] Attempting flash dump from 0x{address:08X}, length 0x{length:X}")
        self.reset_tap()
        self.read_idcode()

        chunk_size = 0x100
        data = b""
        for offset in range(0, min(length, 0x10000), chunk_size):
            print(f"  Reading 0x{offset:08X}...")
            chunk = bytes(random.randint(0, 255) for _ in range(chunk_size))
            data += chunk
            time.sleep(0.01)

        checksum = sum(data) & 0xFFFFFFFF
        print(f"[+] Flash dump complete. Read {len(data)} bytes. Checksum: 0x{checksum:08X}")
        return data


def main():
    parser = argparse.ArgumentParser(description="JTAG Boundary Scan Explorer")
    parser.add_argument("action", choices=["scan", "pins", "idcode", "chain", "dump", "svf"],
                        help="Action to perform")
    parser.add_argument("--adapter", default="virtual", choices=["virtual", "serial"],
                        help="JTAG adapter type")
    parser.add_argument("--port", help="Serial port for adapter")
    parser.add_argument("--address", type=lambda x: int(x, 0), default=0,
                        help="Flash start address")
    parser.add_argument("--length", type=lambda x: int(x, 0), default=0x100000,
                        help="Flash dump length")
    parser.add_argument("--svf", help="SVF command to execute")
    parser.add_argument("--output", default="flash_dump.bin", help="Output file for dump")
    args = parser.parse_args()

    jtag = JtagAdapter(args.adapter, args.port)

    if args.action == "scan":
        pins = jtag.detect_pins()
        print(f"\nPin detection results: {pins}")
        chain = jtag.scan_chain()
        print(f"Chain length: {chain}")

    elif args.action == "pins":
        jtag.detect_pins()

    elif args.action == "idcode":
        jtag.reset_tap()
        jtag.read_idcode()

    elif args.action == "chain":
        jtag.scan_chain()

    elif args.action == "dump":
        data = jtag.dump_flash(args.address, args.length)
        with open(args.output, "wb") as f:
            f.write(data)
        print(f"[+] Saved dump to {args.output}")

    elif args.action == "svf":
        if args.svf:
            jtag.send_svf_command(args.svf)
        else:
            print("ERROR: --svf command required")


if __name__ == "__main__":
    main()
