"""
Receive packets on Raspberry Pi 5 using CC1101 at 433.92 MHz.

Usage:
    python receive.py
    python receive.py --mode ook --count 5
    python receive.py --freq 433.92 --mode gfsk --timeout 30

Install: pip install spidev RPi.GPIO
"""

import sys
import time
import argparse
from cc1101 import CC1101


def build_parser():
    p = argparse.ArgumentParser(description="CC1101 receiver for Raspberry Pi 5")
    p.add_argument(
        "--mode",
        choices=["gfsk", "ook", "fsk"],
        default="gfsk",
        help="Modulation mode (default: gfsk)",
    )
    p.add_argument(
        "--freq",
        type=float,
        default=433.92,
        help="Carrier frequency in MHz (default: 433.92)",
    )
    p.add_argument(
        "--count",
        type=int,
        default=0,
        help="Stop after receiving N packets (0 = infinite, default: 0)",
    )
    p.add_argument(
        "--timeout",
        type=float,
        default=0,
        help="Total receive timeout in seconds (0 = infinite, default: 0)",
    )
    p.add_argument(
        "--pkt-timeout",
        type=float,
        default=5.0,
        help="Per-packet wait timeout in seconds (default: 5.0)",
    )
    p.add_argument("--gdo0", type=int, default=25)
    p.add_argument("--gdo2", type=int, default=24)
    return p


def main():
    args = build_parser().parse_args()

    radio = CC1101(gdo0_pin=args.gdo0, gdo2_pin=args.gdo2)

    try:
        radio.open()

        info = radio.get_chip_info()
        print(f"CC1101 found: partnum=0x{info['partnum']:02X} version=0x{info['version']:02X}")

        if args.mode == "ook":
            radio.configure_433mhz_ook()
            print("Mode: OOK @ 433.92 MHz")
        elif args.mode == "fsk":
            radio.configure_433mhz_fsk_38k4()
            print("Mode: 2-FSK @ 433.92 MHz, 38400 baud")
        else:
            radio.configure_433mhz_gfsk_4800()
            print("Mode: GFSK @ 433.92 MHz, 4800 baud")

        if args.freq != 433.92:
            radio.set_frequency(args.freq * 1e6)
            print(f"Frequency overridden: {args.freq} MHz")

        print(f"\nListening... (Ctrl+C to stop)")
        if args.count:
            print(f"Will stop after {args.count} packet(s).")
        if args.timeout:
            print(f"Timeout: {args.timeout}s")

        received = 0
        start = time.time()

        while True:
            if args.count and received >= args.count:
                break
            if args.timeout and (time.time() - start) >= args.timeout:
                print("Total timeout reached.")
                break

            result = radio.receive_with_status(timeout=args.pkt_timeout)
            payload, rssi, lqi, crc_ok = result

            if payload is None:
                print("  (no packet received in window, continuing...)")
                continue

            received += 1
            elapsed = time.time() - start

            try:
                text = payload.decode("utf-8")
                display = repr(text)
            except UnicodeDecodeError:
                text = None
                display = payload.hex()

            print(f"\n[{elapsed:.2f}s] Packet #{received}")
            print(f"  Payload ({len(payload)} bytes): {display}")
            print(f"  Hex: {payload.hex()}")
            if rssi is not None:
                print(f"  RSSI: {rssi:.1f} dBm  LQI: {lqi}  CRC OK: {crc_ok}")

        print(f"\nTotal received: {received} packet(s).")

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        radio.idle()
        radio.close()


if __name__ == "__main__":
    main()
