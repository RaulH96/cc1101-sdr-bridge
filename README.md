# CC1101 + RTL-SDR — Wireless communication on 433 MHz

**Raspberry Pi 5 transmits via CC1101 module → PC receives via RTL-SDR dongle**

Full Python stack: SPI driver, GFSK demodulator, packet decoder, image transmission, and real-time signal visualizer — built and documented from scratch.

---

## Results

### Signal diagnostic — IQ, FM demodulation and decoded packet structure

![Signal diagnostic](Resultados/diagnostico_senal.png)

### Image received over the air (64×64 px, fragmented in 60-byte packets)

![Received image](Resultados/imagen_recibida.png)

### Text transmission demo

![Text demo](Resultados/PruebaTexto.gif)

### Image transmission demo — live reconstruction over the air

![Image demo](Resultados/PruebaImagen.gif)

---

## What makes this driver different

Most CC1101 Python libraries available online are partial ports from Arduino:

| Feature | This driver | Typical Python libs |
|---------|------------|---------------------|
| Full register map (datasheet) | ✅ All 47 registers | ⚠️ Subset only |
| Raspberry Pi 5 compatible | ✅ Tested | ❌ Often Pi 3/4 only |
| GFSK / OOK / FSK / 4-FSK | ✅ All modes | ⚠️ Usually OOK only |
| Variable packet length | ✅ | ⚠️ Fixed only |
| CRC hardware | ✅ | ✅ |
| RSSI + LQI reading | ✅ | ⚠️ Rarely |
| GDO pin config | ✅ Full | ❌ |
| PA table management | ✅ | ❌ |
| RTL-SDR receiver | ✅ Included | ❌ |
| Signal visualizer | ✅ PNG diagnostic | ❌ |

---

## Hardware

### Components

- Raspberry Pi 5 (also works on Pi 4)
- CC1101 module (any cheap Chinese 433 MHz module)
- RTL-SDR dongle — RTL2832U with R820T/2 tuner (~$10)

### Wiring — CC1101 to Raspberry Pi 5

| CC1101 | Raspberry Pi 5 (BCM) | Physical pin | Function |
|--------|----------------------|--------------|----------|
| VCC | 3.3V | Pin 1 or 17 | Power — **never 5V** |
| GND | GND | Pin 6 | Ground |
| MOSI | GPIO 10 | Pin 19 | SPI0 MOSI |
| MISO | GPIO 9 | Pin 21 | SPI0 MISO |
| SCK | GPIO 11 | Pin 23 | SPI0 CLK |
| CSN | GPIO 8 | Pin 24 | SPI0 CE0 |
| GDO0 | GPIO 25 | Pin 22 | Packet received interrupt |
| GDO2 | GPIO 24 | Pin 18 | Sync word detect |

> Cheap Chinese CC1101 modules run at 3.3V. Data pins are **always 3.3V** even if the module has an onboard regulator.

---

## Project structure

```
cc1101/
├── cc1101_v1_origin/          # V1 — original working version
│   ├── pi/
│   │   ├── cc1101.py          # Full SPI driver (all datasheet registers)
│   │   ├── transmit.py        # CLI transmitter (GFSK / OOK / FSK)
│   │   └── receive.py         # Pi-to-Pi receiver
│   └── desktop/
│       └── rtl_receiver.py    # RTL-SDR GFSK demodulator for Windows/Linux
│
├── cc1101_v2_text/            # V2 — refactored, cleaner code + visualizer
│   ├── cc1101.py
│   ├── transmisor.py
│   ├── receptor.py            # Full GFSK demodulator pipeline
│   └── visualizar_senal.py   # PNG diagnostic: IQ + FM + decoded bits
│
├── cc1101_v3_Img/             # V3 — image transmission over the air
│   ├── cc1101.py
│   ├── transmisor_img.py      # Fragments image into 60-byte packets
│   └── receptor_img.py        # Reconstructs image live on screen
│
├── Resultados/                # Demo media
│   ├── diagnostico_senal.png
│   ├── imagen_recibida.png
│   ├── PruebaTexto.mp4
│   └── PruebaImagen.mp4
│
└── docs/
    ├── DOCUMENTACION.txt      # Deep technical docs (Spanish)
    └── COMO_USAR.txt
```

---

## Installation

### Raspberry Pi 5

```bash
# Enable SPI
sudo raspi-config
# Interface Options → SPI → Enable → reboot

# Install dependencies
pip install spidev RPi.GPIO

# Verify chip is detected
cd cc1101_v2_text
python3 -c "
from cc1101 import CC1101
r = CC1101(); r.open()
i = r.get_chip_info()
print(f'partnum=0x{i[\"partnum\"]:02X} version=0x{i[\"version\"]:02X}')
# Expected: partnum=0x00 version=0x14
r.close()
"
```

### PC / Desktop (Windows or Linux)

```bash
# Install RTL-SDR driver (Windows only)
# 1. Plug in the dongle
# 2. Download Zadig: https://zadig.akeo.ie/
# 3. Options → List All Devices
# 4. Select "Bulk-In, Interface (Interface 0)"
# 5. Install WinUSB driver

# Install Python dependencies
pip install pyrtlsdr numpy scipy matplotlib
```

---

## Usage

### V2 — Text transmission (recommended)

**Pi — transmit:**
```bash
cd cc1101_v2_text
python3 transmisor.py
# Transmits "Hola desde Pi5 Dr. Alfonso" in a loop every 0.5s
```

**PC — receive:**
```bash
cd cc1101_v2_text
python receptor.py
```

**PC — receive + generate signal diagnostic PNG:**
```bash
# The visualizer runs automatically when a packet is decoded.
# Output: cc1101_v2_text/diagnostico_senal.png
python receptor.py
```

**PC — spectrum scan (find exact frequency):**
```bash
cd cc1101_v1_origin/desktop
python rtl_receiver.py --scan
# Shows energy peak around 433.92 MHz when Pi transmits
```

**PC — other options (v1):**
```bash
python rtl_receiver.py                        # GFSK 4800 baud (default)
python rtl_receiver.py --mode ook             # OOK mode
python rtl_receiver.py --mode fsk --rate 38400  # FSK 38400 baud
python rtl_receiver.py --verbose              # Debug output
python rtl_receiver.py --count 3             # Stop after 3 packets
python rtl_receiver.py --gain 30             # Manual gain
python rtl_receiver.py --freq 434.22         # Manual frequency (MHz)
python rtl_receiver.py --gain-sweep          # Find optimal gain
python rtl_receiver.py --plot-burst          # Capture strongest burst
```

**Pi — transmit options (v1):**
```bash
cd cc1101_v1_origin/pi
python3 transmit.py "Hello from Pi 5"
python3 transmit.py --mode ook "OOK message"
python3 transmit.py --mode fsk --rate 38400 "FSK fast"
python3 transmit.py --repeat 10 --delay 1.0 "ping"
python3 transmit.py --power 7 "max power"   # +10 dBm
```

### V3 — Image transmission

```bash
# Pi — transmit image (fragments into 60-byte packets)
cd cc1101_v3_Img
python3 transmisor_img.py              # sends imagen.jpg
python3 transmisor_img.py myphoto.png  # sends custom image

# PC — receive and reconstruct live
python receptor_img.py
# Shows live reconstruction window as packets arrive
```

---

## Driver API — cc1101.py

```python
from cc1101 import CC1101, MOD_GFSK, MOD_OOK, MOD_4FSK

r = CC1101(gdo0_pin=25, gdo2_pin=24)
r.open()

# Quick config
r.configure_433mhz_gfsk_4800()     # GFSK 4800 baud, 433 MHz, ready to use

# Manual config
r.reset()
r.set_frequency(433_920_000)        # Hz
r.set_data_rate(9600)               # baud
r.set_modulation(MOD_GFSK)
r.set_rx_bandwidth(200_000)         # Hz
r.set_deviation(38_000)             # Hz (FSK/GFSK)
r.set_sync_word(0xD3, 0x91)
r.set_packet_length_mode(1)         # 0=fixed, 1=variable
r.enable_crc(True)
r.enable_whitening(False)
r.set_num_preamble(4)               # bytes
r.set_output_power(5)               # 0–7 index into PA table
r.set_gdo0(0x06)                    # GDO0 = sync word detect
r.write_patable(CC1101.PA_TABLE_433)

# Transmit / receive
r.transmit(b"Hello")
packet = r.receive(timeout=5.0)     # returns bytes or None

# Status
info = r.get_chip_info()            # {'partnum': 0x00, 'version': 0x14}
rssi = r.get_rssi()                 # dBm
lqi  = r.get_lqi()                  # 0–127 (lower = better)
regs = r.dump_registers()           # dict of all register values
r.print_status()

r.idle()
r.close()
```

### PA Table — output power at 433 MHz

| Index | Power |
|-------|-------|
| 0 | −30 dBm |
| 1 | −20 dBm |
| 2 | −15 dBm |
| 3 | −10 dBm |
| 4 | 0 dBm |
| 5 | ~0 dBm (default) |
| 6 | +5 dBm |
| 7 | +10 dBm |

---

## How it works — signal chain

```
Raspberry Pi 5
  └─[SPI]──→ CC1101 @ 433.842 MHz GFSK 4800 baud
                  └─[RF over the air]──→ RTL-SDR dongle
                                              └─[USB]──→ PC

PC demodulation pipeline (receptor.py):

  IQ samples (1 MSps)
    │
    ├─ 1. Remove DC offset
    ├─ 2. freq_shift(-200 kHz)      ← avoids RTL-SDR DC spike
    ├─ 3. Butterworth lowpass ±100 kHz
    ├─ 4. FM discriminator           angle(IQ[n] × conj(IQ[n-1]))
    ├─ 5. Lowpass at 1.1 × 4800 Hz  smooth noise
    ├─ 6. DC block filter            remove freq offset
    ├─ 7. Clock recovery (16 phases) find bit center
    └─ 8. Sync word + CRC check      validate packet
```

### Packet structure over the air

```
[Preamble 0xAAAA] [Sync 0xD391] [Length] [Data] [CRC-16]
   4 bytes (6.7ms)  2 bytes        1 byte   N≤63   2 bytes
```

### Expected terminal output

```
Pi (transmitting):                 PC (receiving):
──────────────────                 ───────────────────────────────────
python3 transmisor.py              python receptor.py
CC1101 detectado: 0x00 v0x14
Modo: GFSK @ 433.92 MHz            Escuchando en 433.6428 MHz ...
TX #1: OK
TX #2: OK                          [0.82s] PAQUETE #1
TX #3: OK                            Texto   : 'Hola desde Pi5 Dr. Alfonso'
                                     Potencia: -4.1 dBFS
                                     → diagnostico_senal.png guardado
```

---

## CC1101 registers reference

| Register | Function |
|----------|----------|
| FREQ2/1/0 | Carrier frequency |
| MDMCFG4/3 | RX bandwidth + data rate |
| MDMCFG2 | Modulation + sync word mode |
| MDMCFG1/0 | Preamble length + channel spacing |
| DEVIATN | FSK/GFSK frequency deviation |
| PKTCTRL0/1 | Packet format |
| PKTLEN | Fixed packet length |
| SYNC1/0 | Sync word |
| ADDR | Node address |
| AGCCTRL2/1/0 | Automatic gain control |
| FREND0 | PA table index |
| IOCFG0/2 | GDO pin function |

---

## Troubleshooting

**No signal detected:**
1. Run `--scan` to find the exact frequency — cheap CC1101 crystals drift ±50–200 kHz
2. Try `--freq 434.22` (adjust in 10 kHz steps)
3. Move antennas closer — cheap RTL-SDR has limited sensitivity
4. Increase Pi TX power: `--power 7`
5. Try OOK mode first — simpler to detect

**Packets received but garbled:**
- CRC mismatch = bit errors → reduce distance or increase power
- Check that baud rate matches on both sides (default 4800)

**RTL-SDR not detected (Windows):**
- Run Zadig and reinstall WinUSB driver
- Try a different USB port (USB 2.0 preferred)

---

## Technical parameters

| Parameter | Value |
|-----------|-------|
| Nominal frequency | 433.920 MHz |
| Actual frequency (crystal error −176 ppm) | 434.224 MHz |
| RTL-SDR tuned to | 434.024 MHz (−200 kHz offset) |
| Modulation | GFSK, BT=0.5 |
| Baud rate | 4800 bps |
| Deviation | ±20 kHz |
| Preamble | 4 bytes (0xAAAAAAAA) |
| Sync word | 0xD391 |
| Max payload | 63 bytes |
| CRC | 16-bit, polynomial 0x8005 |
| Sample rate (RTL-SDR) | 1,000,000 sps |
| Samples per bit | 208.33 |
| Clock recovery phases | 16 |

---

## License

MIT License — Copyright (c) 2026 Luis Raúl Heredia de la Cruz (RaulH96)

See [LICENSE](LICENSE) for full text.
