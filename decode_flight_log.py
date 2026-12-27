import csv
import struct
import sys
from pathlib import Path

HEADER_FMT = "<4sHHHH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)  # 12 bytes

RECORD_FMT = "<IIffffiiiiiHiBB"
RECORD_SIZE = struct.calcsize(RECORD_FMT)  # 52 bytes

CSV_COLUMNS = [
    "timestamp_s",
    "gps_itow_ms",
    "pitch_deg",
    "roll_deg",
    "yaw_deg",
    "g_force_total",
    "latitude_deg",
    "longitude_deg",
    "altitude_msl_m",
    "ground_speed_ms",
    "climb_rate_ms",
    "voltage_v",
    "current_a",
    "num_sv",
]


def decode_bin(bin_path: Path) -> Path:
    raw = bin_path.read_bytes()
    if len(raw) < HEADER_SIZE:
        raise ValueError("File too small to contain ATLS header.")

    magic, version, rec_size, rate_hz, flags = struct.unpack(HEADER_FMT, raw[:HEADER_SIZE])
    if magic != b"ATLS" or rec_size != RECORD_SIZE:
        raise ValueError(f"Invalid header: magic={magic!r}, rec_size={rec_size}")

    csv_path = bin_path.with_suffix(".csv")
    valid_rows = 0
    corrupt_rows = 0

    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_COLUMNS)

        for offset in range(HEADER_SIZE, len(raw) - RECORD_SIZE + 1, RECORD_SIZE):
            chunk = raw[offset : offset + RECORD_SIZE]
            xor_check = 0
            for b in chunk[:-1]:
                xor_check ^= b
            if xor_check != chunk[-1]:
                corrupt_rows += 1
                continue

            (
                ts_us,
                itow_ms,
                pitch,
                roll,
                yaw,
                g_force,
                lat7,
                lon7,
                alt_mm,
                gs_mms,
                vd_mms,
                volt_mv,
                curr_ma,
                num_sv,
                _,
            ) = struct.unpack(RECORD_FMT, chunk)

            writer.writerow([
                f"{ts_us * 1e-6:.6f}",
                itow_ms,
                f"{pitch:.3f}",
                f"{roll:.3f}",
                f"{yaw:.3f}",
                f"{g_force:.3f}",
                f"{lat7 * 1e-7:.7f}",
                f"{lon7 * 1e-7:.7f}",
                f"{alt_mm * 1e-3:.3f}",
                f"{gs_mms * 1e-3:.3f}",
                f"{-vd_mms * 1e-3:.3f}",
                f"{volt_mv * 1e-3:.3f}",
                f"{curr_ma * 1e-3:.3f}",
                num_sv,
            ])
            valid_rows += 1

    print(
        f"Decoded {bin_path.name} (v{version}, {rate_hz} Hz, flags=0x{flags:02X}): "
        f"{valid_rows} valid records, {corrupt_rows} checksum errors -> {csv_path.name}"
    )
    return csv_path


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python decode_flight_log.py <flight_000.bin>")
        sys.exit(1)
    decode_bin(Path(sys.argv[1]))