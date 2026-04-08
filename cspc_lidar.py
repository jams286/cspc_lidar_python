"""
CSPC M1C1 Mini LIDAR Python Driver
Supports M1C1_Mini_v1, M1C1_Mini_v2, M1CT_Coin_Plus, M1CT_Coin_D2.
Protocol reverse-engineered from the official ROS1 SDK.
"""

import serial
import struct
import math
import time
import threading
import logging
from dataclasses import dataclass, field
from typing import List, Optional, Callable

logger = logging.getLogger(__name__)

# ─── Commands (Host → LIDAR, 4 bytes each) ─────────────────────────────────

CMD_START = bytes([0xAA, 0x55, 0xF0, 0x0F])
CMD_STOP = bytes([0xAA, 0x55, 0xF5, 0x0A])
CMD_LOW_EXPOSURE = bytes([0xAA, 0x55, 0xF1, 0x0E])
CMD_HIGH_EXPOSURE = bytes([0xAA, 0x55, 0xF2, 0x0D])
CMD_GET_VERSION = bytes([0xAA, 0x55, 0xFC, 0x03])

# ─── LIDAR versions ────────────────────────────────────────────────────────

VERSION_M1C1_MINI_V1 = 1       # 115200 baud, no intensity, 2 bytes/sample
VERSION_M1C1_MINI_V2 = 2       # 150000 baud (or 230400 via launch), intensity, 3 bytes/sample
VERSION_M1CT_COIN_PLUS = 3     # 115200 baud, no intensity, 3 bytes/sample, fixed 36-byte packets
VERSION_M1CT_COIN_D2 = 4       # 230400 baud, intensity, 3 bytes/sample

DEFAULT_BAUD_RATES = {
    VERSION_M1C1_MINI_V1: 115200,
    VERSION_M1C1_MINI_V2: 150000,
    VERSION_M1CT_COIN_PLUS: 115200,
    VERSION_M1CT_COIN_D2: 230400,
}

# ─── Data structures ───────────────────────────────────────────────────────

@dataclass
class LidarPoint:
    """A single LIDAR measurement point."""
    angle_deg: float   # 0..360
    range_m: float     # distance in meters (0 = invalid)
    quality: int       # signal quality / intensity (meaning varies by version)

@dataclass
class LidarScan:
    """A complete 360-degree scan."""
    points: List[LidarPoint] = field(default_factory=list)
    scan_freq_hz: float = 0.0
    timestamp: float = 0.0

# ─── Protocol helpers ───────────────────────────────────────────────────────

def _angle_correction(distance_mm: int) -> float:
    """Parallax correction in degrees for v1/v2 format."""
    if distance_mm == 0:
        return 0.0
    return math.degrees(math.atan(19.16 * (distance_mm - 90.15) / (90.15 * distance_mm)))


def _checksum_v1v2(header_rest: bytes, samples_raw: bytes, n: int, has_intensity: bool) -> int:
    """XOR checksum for M1C1 v1/v2 packets."""
    fsa_raw = header_rest[2] | (header_rest[3] << 8)
    lsa_raw = header_rest[4] | (header_rest[5] << 8)

    cs = 0x55AA ^ fsa_raw

    if not has_intensity:
        for i in range(n):
            val = samples_raw[i * 2] | (samples_raw[i * 2 + 1] << 8)
            cs ^= val
    else:
        for i in range(n):
            b0 = samples_raw[i * 3]
            b1 = samples_raw[i * 3 + 1]
            b2 = samples_raw[i * 3 + 2]
            cs ^= b0
            cs ^= (b1 | (b2 << 8))

    ct_n = header_rest[0] | (header_rest[1] << 8)
    cs ^= ct_n
    cs ^= lsa_raw
    return cs & 0xFFFF


def _checksum_coin(packet: bytes) -> int:
    """15-bit rotating checksum for M1CT Coin packets (first 34 bytes → 17 words)."""
    chk32 = 0
    for i in range(17):
        word = packet[2 * i] | (packet[2 * i + 1] << 8)
        chk32 = ((chk32 << 1) + word) & 0xFFFFFFFF
    cs = (chk32 & 0x7FFF) + (chk32 >> 15)
    return cs & 0x7FFF


# ─── LIDAR driver class ────────────────────────────────────────────────────

class CSPCLidar:
    """
    Driver for CSPC M1C1 Mini / M1CT Coin LIDAR sensors.

    Usage:
        lidar = CSPCLidar(port="COM3", version=2, baud_rate=230400)
        lidar.start()
        for scan in lidar.iter_scans():
            for point in scan.points:
                print(f"  {point.angle_deg:.1f}°  {point.range_m:.3f}m")
        lidar.stop()
    """

    def __init__(
        self,
        port: str = "COM3",
        version: int = VERSION_M1C1_MINI_V2,
        baud_rate: Optional[int] = None,
        min_range: float = 0.10,
        max_range: float = 10.0,
        min_angle: float = 0.0,
        max_angle: float = 360.0,
    ):
        self.port = port
        self.version = version
        self.baud_rate = baud_rate or DEFAULT_BAUD_RATES.get(version, 230400)
        self.min_range = min_range
        self.max_range = max_range
        self.min_angle = min_angle
        self.max_angle = max_angle

        self._serial: Optional[serial.Serial] = None
        self._running = False

        # Protocol details derived from version
        self._is_coin = version == VERSION_M1CT_COIN_PLUS
        self._has_intensity = version in (VERSION_M1C1_MINI_V2, VERSION_M1CT_COIN_D2)
        self._bytes_per_sample = 3 if version != VERSION_M1C1_MINI_V1 else 2

    # ── Connection management ───────────────────────────────────────────

    def connect(self):
        """Open the serial port."""
        self._serial = serial.Serial(
            port=self.port,
            baudrate=self.baud_rate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=2.0,
        )
        self._serial.setDTR(False)
        logger.info("Connected to %s @ %d baud (version %d)", self.port, self.baud_rate, self.version)

    def disconnect(self):
        """Close the serial port."""
        if self._serial and self._serial.is_open:
            self._serial.close()
            logger.info("Disconnected")

    def start(self):
        """Connect and start the LIDAR motor/scanning."""
        self.connect()
        time.sleep(1.0)
        self._serial.write(CMD_START)
        self._running = True
        time.sleep(0.5)
        logger.info("LIDAR started")

    def stop(self):
        """Stop the LIDAR and disconnect."""
        self._running = False
        if self._serial and self._serial.is_open:
            self._serial.write(CMD_STOP)
            time.sleep(0.1)
        self.disconnect()
        logger.info("LIDAR stopped")

    # ── Low-level reading ───────────────────────────────────────────────

    def _read_exact(self, n: int) -> bytes:
        """Read exactly n bytes, raising on timeout."""
        data = self._serial.read(n)
        if len(data) != n:
            raise TimeoutError(f"Expected {n} bytes, got {len(data)}")
        return data

    # ── v1/v2 packet reader ─────────────────────────────────────────────

    def _sync_v1v2(self) -> None:
        """Synchronize to the 0xAA 0x55 header."""
        while self._running:
            b = self._serial.read(1)
            if len(b) == 0:
                continue
            if b[0] == 0xAA:
                b2 = self._serial.read(1)
                if len(b2) and b2[0] == 0x55:
                    return
        raise StopIteration("LIDAR stopped")

    def _read_packet_v1v2(self) -> Optional[dict]:
        """Read one v1/v2 data packet. Returns dict with points and metadata."""
        self._sync_v1v2()

        # Read remaining 8 header bytes: CT, N, FSA_L, FSA_H, LSA_L, LSA_H, CS_L, CS_H
        hdr = self._read_exact(8)
        ct = hdr[0]
        n = hdr[1]

        if n == 0 or n > 256:
            return None

        fsa_raw = hdr[2] | (hdr[3] << 8)
        lsa_raw = hdr[4] | (hdr[5] << 8)
        cs_stored = hdr[6] | (hdr[7] << 8)

        # Validate check bits
        if not (fsa_raw & 1) or not (lsa_raw & 1):
            logger.debug("Angle checkbit error, skipping packet")
            return None

        fsa_deg = (fsa_raw >> 1) / 64.0
        lsa_deg = (lsa_raw >> 1) / 64.0

        # Read sample data
        sample_bytes = n * self._bytes_per_sample
        samples_raw = self._read_exact(sample_bytes)

        # Verify checksum
        cs_calc = _checksum_v1v2(hdr, samples_raw, n, self._has_intensity)
        if cs_calc != cs_stored:
            logger.debug("Checksum mismatch: calc=0x%04X stored=0x%04X", cs_calc, cs_stored)
            return None

        # Decode metadata
        is_ring_start = bool(ct & 0x01)
        scan_freq = (ct >> 1) if is_ring_start else 0

        # Compute angle interval
        interval = 0.0
        if n > 1:
            if lsa_deg < fsa_deg:
                if fsa_deg > 270.0 and lsa_deg < 90.0:
                    interval = (360.0 + lsa_deg - fsa_deg) / (n - 1)
            else:
                interval = (lsa_deg - fsa_deg) / (n - 1)

        # Decode each sample
        points = []
        for i in range(n):
            if not self._has_intensity:
                raw = samples_raw[i * 2] | (samples_raw[i * 2 + 1] << 8)
                dist_mm = raw >> 2
                quality = raw & 0x03
            else:
                b0 = samples_raw[i * 3]
                b1 = samples_raw[i * 3 + 1]
                b2 = samples_raw[i * 3 + 2]
                dist_mm = (b2 << 6) | (b1 >> 2)
                quality = ((b1 & 0x03) << 6) | (b0 >> 2)

            corr = _angle_correction(dist_mm)
            angle = (fsa_deg + interval * i + corr) % 360.0
            range_m = dist_mm / 1000.0

            points.append(LidarPoint(angle_deg=angle, range_m=range_m, quality=quality))

        return {
            "is_ring_start": is_ring_start,
            "scan_freq": scan_freq,
            "points": points,
        }

    # ── Coin packet reader ──────────────────────────────────────────────

    def _sync_coin(self) -> bytes:
        """Synchronize to the 0x55 0xAA 0x83 0x08 coin header."""
        while self._running:
            b = self._serial.read(1)
            if len(b) == 0:
                continue
            if b[0] == 0x55:
                b2 = self._serial.read(1)
                if len(b2) and b2[0] == 0xAA:
                    b3 = self._serial.read(1)
                    if len(b3) and b3[0] == 0x83:
                        b4 = self._serial.read(1)
                        if len(b4) and b4[0] == 0x08:
                            return b'\x55\xAA\x83\x08'
        raise StopIteration("LIDAR stopped")

    def _read_packet_coin(self) -> Optional[dict]:
        """Read one 36-byte Coin packet."""
        FRAME_ANGLE_BASE = 0xA000
        FRAME_ANGLE_RANGE = 90 * 256  # 23040

        header = self._sync_coin()
        rest = self._read_exact(32)
        packet = header + rest

        # Checksum
        cs_stored = packet[34] | (packet[35] << 8)
        cs_calc = _checksum_coin(packet)
        if cs_calc != cs_stored:
            logger.debug("Coin checksum mismatch: calc=0x%04X stored=0x%04X", cs_calc, cs_stored)
            return None

        # Angles
        start_raw = packet[6] | (packet[7] << 8)
        stop_raw = packet[32] | (packet[33] << 8)

        start_deg = 360.0 * (start_raw - FRAME_ANGLE_BASE) / FRAME_ANGLE_RANGE
        stop_deg = 360.0 * (stop_raw - FRAME_ANGLE_BASE) / FRAME_ANGLE_RANGE

        # Clamp angles
        start_deg = start_deg % 360.0
        stop_deg = stop_deg % 360.0

        n = 8
        if stop_raw < start_raw:
            delta = 360.0 - start_deg + stop_deg
        else:
            delta = stop_deg - start_deg
        interval = delta / (n - 1) if n > 1 else 0

        points = []
        for i in range(n):
            offset = 8 + i * 3
            d0 = packet[offset]
            d1 = packet[offset + 1]
            d2 = packet[offset + 2]

            dist_mm = (d0 | (d1 << 8)) & 0x3FFF
            quality = d2 >> 2

            angle = (start_deg + interval * i) % 360.0
            range_m = dist_mm / 1000.0

            points.append(LidarPoint(angle_deg=angle, range_m=range_m, quality=quality))

        return {"is_ring_start": False, "scan_freq": 0, "points": points}

    # ── High-level scan iterator ────────────────────────────────────────

    def _filter_point(self, p: LidarPoint) -> bool:
        """Return True if point passes the range/angle filters."""
        if p.range_m < self.min_range or p.range_m > self.max_range:
            return False
        if p.range_m == 0:
            return False
        if self.min_angle <= self.max_angle:
            if p.angle_deg < self.min_angle or p.angle_deg > self.max_angle:
                return False
        else:
            # Wrapping range (e.g., min=350, max=10)
            if self.max_angle < p.angle_deg < self.min_angle:
                return False
        return True

    def iter_scans(self):
        """
        Generator that yields complete LidarScan objects, one per 360° revolution.
        Call start() before iterating.
        """
        if self._is_coin:
            yield from self._iter_scans_coin()
        else:
            yield from self._iter_scans_v1v2()

    def _iter_scans_v1v2(self):
        scan_buf: List[LidarPoint] = []
        last_freq = 0.0

        while self._running:
            try:
                pkt = self._read_packet_v1v2()
            except (TimeoutError, StopIteration):
                continue
            except serial.SerialException:
                logger.error("Serial error, stopping")
                break

            if pkt is None:
                continue

            if pkt["is_ring_start"] and scan_buf:
                scan = LidarScan(
                    points=[p for p in scan_buf if self._filter_point(p)],
                    scan_freq_hz=last_freq,
                    timestamp=time.time(),
                )
                yield scan
                scan_buf = []

            if pkt["scan_freq"]:
                last_freq = pkt["scan_freq"]

            scan_buf.extend(pkt["points"])

    def _iter_scans_coin(self):
        scan_buf: List[LidarPoint] = []
        prev_angle = None

        while self._running:
            try:
                pkt = self._read_packet_coin()
            except (TimeoutError, StopIteration):
                continue
            except serial.SerialException:
                logger.error("Serial error, stopping")
                break

            if pkt is None:
                continue

            for p in pkt["points"]:
                # Detect scan boundary by angle wraparound
                if prev_angle is not None and prev_angle > 350.0 and p.angle_deg < 10.0:
                    if scan_buf:
                        scan = LidarScan(
                            points=[pt for pt in scan_buf if self._filter_point(pt)],
                            timestamp=time.time(),
                        )
                        yield scan
                        scan_buf = []

                scan_buf.append(p)
                prev_angle = p.angle_deg

    def get_one_scan(self, timeout: float = 5.0) -> Optional[LidarScan]:
        """Convenience: return a single complete scan (blocking)."""
        deadline = time.time() + timeout
        for scan in self.iter_scans():
            return scan
            if time.time() > deadline:
                return None
        return None
