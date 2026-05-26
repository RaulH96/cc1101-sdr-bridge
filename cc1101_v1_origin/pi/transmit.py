"""
Transmit a message from Raspberry Pi 5 using CC1101 at 433.92 MHz GFSK.

Usage:
    python transmit.py "Hello from Pi"
    python transmit.py --mode ook "Hello OOK"
    python transmit.py --repeat 10 --delay 1.0 "ping"

# Loop infinito hasta Ctrl+C
python3 transmit.py --loop "Hola desde Pi"

# O equivalente con --repeat 0
python3 transmit.py --repeat 0 "Hola desde Pi"

# Loop cada 2 segundos
python3 transmit.py --loop --delay 2.0 "ping"

# OOK en loop rápido (cada 0.3s)
python3 transmit.py --loop --mode ook --delay 0.3 "test OOK"


Install: pip install spidev RPi.GPIO
Enable SPI on Pi: sudo raspi-config -> Interface Options -> SPI
"""

import sys
import time
import argparse
from cc1101 import (
    CC1101,
    MOD_GFSK, MOD_OOK, MOD_2FSK,
)


def build_parser():
    p = argparse.ArgumentParser(description="CC1101 transmitter for Raspberry Pi 5")
    p.add_argument("message", help="Text message to transmit")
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
        "--power",
        type=int,
        default=5,
        choices=range(8),
        metavar="0-7",
        help="PA table index 0=-30dBm ... 7=+10dBm (default: 5 ≈ 0dBm)",
    )
    p.add_argument(
        "--repeat",
        type=int,
        default=1,
        help="How many times to send (default: 1, use 0 for infinite loop)",
    )
    p.add_argument(
        "--loop",
        action="store_true",
        help="Send continuously until Ctrl+C (same as --repeat 0)",
    )
    p.add_argument(
        "--delay",
        type=float,
        default=0.5,
        help="Seconds between transmissions (default: 0.5)",
    )
    p.add_argument(
        "--gdo0",
        type=int,
        default=25,
        help="BCM GPIO pin for GDO0 (default: 25)",
    )
    p.add_argument(
        "--gdo2",
        type=int,
        default=24,
        help="BCM GPIO pin for GDO2 (default: 24)",
    )
    return p


def main():
    args = build_parser().parse_args()

    radio = CC1101(gdo0_pin=args.gdo0, gdo2_pin=args.gdo2)

    try:
        radio.open()

        info = radio.get_chip_info()
        print(f"CC1101 found: partnum=0x{info['partnum']:02X} version=0x{info['version']:02X}")

        # Apply preset config based on mode
        if args.mode == "ook":
            radio.configure_433mhz_ook()
            print("Mode: OOK @ 433.92 MHz, 4800 baud")
        elif args.mode == "fsk":
            radio.configure_433mhz_fsk_38k4()
            print("Mode: 2-FSK @ 433.92 MHz, 38400 baud")
        else:
            radio.configure_433mhz_gfsk_4800()
            print("Mode: GFSK @ 433.92 MHz, 4800 baud")

        # Override frequency if specified
        if args.freq != 433.92:
            radio.set_frequency(args.freq * 1e6)
            print(f"Frequency overridden: {args.freq} MHz")

        # Set output power
        radio.set_output_power(args.power)
        print(f"Output power index: {args.power}")

        payload = args.message.encode("utf-8")
        if len(payload) > 63:
            print("Warning: message truncated to 63 bytes for variable-length mode")
            payload = payload[:63]

        infinite = args.loop or args.repeat == 0
        total = args.repeat if not infinite else "∞"

        print(f"\nTransmitting: {args.message!r} ({len(payload)} bytes)")
        print(f"Hex:    {payload.hex()}")
        print(f"Repeat: {total}  Delay: {args.delay}s  (Ctrl+C to stop)")

        i = 0
        while infinite or i < args.repeat:
            ok = radio.transmit(payload)
            i += 1
            status = "OK" if ok else "FAIL"
            print(f"  TX #{i}: {status}", flush=True)
            time.sleep(args.delay)

        print("\nDone.")

    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        radio.idle()
        radio.close()


if __name__ == "__main__":
    main()
