# CC1101 Driver — Raspberry Pi 5 + RTL-SDR Desktop Receiver

Transmite un mensaje desde una Pi 5 con el módulo CC1101 chino a 433 MHz
y recíbelo en la desktop usando un dongle RTL-SDR azul (RTL2832U).

---

## Estructura

```
cc1101/
├── pi/
│   ├── cc1101.py      # Driver completo CC1101 (todos los registros del datasheet)
│   ├── transmit.py    # Script de transmisión con argumentos CLI
│   └── receive.py     # Script de recepción Pi-a-Pi
└── desktop/
    └── rtl_receiver.py  # Receptor SDR para Windows/Linux
```

---

## 1. Hardware — Wiring CC1101 a Raspberry Pi 5

| CC1101 Pin | Raspberry Pi 5 (BCM) | Descripción |
|-----------|----------------------|-------------|
| VCC       | 3.3V (pin 1 o 17)   | Alimentación — **nunca 5V** |
| GND       | GND (pin 6)         | Tierra |
| MOSI      | GPIO 10 (pin 19)    | SPI0 MOSI |
| MISO      | GPIO 9  (pin 21)    | SPI0 MISO |
| SCK       | GPIO 11 (pin 23)    | SPI0 CLK |
| CSN       | GPIO 8  (pin 24)    | SPI0 CE0 |
| GDO0      | GPIO 25 (pin 22)    | Packet received / configurable |
| GDO2      | GPIO 24 (pin 18)    | Sync word / configurable |

> Los módulos chinos CC1101 normalmente funcionan a 3.3V. Verificar la
> serigrafía del módulo — algunos tienen regulador onboard y aceptan 5V en VCC,
> pero **los pines de datos siempre son 3.3V**.

---

## 2. Raspberry Pi 5 — Setup

### Habilitar SPI

```bash
sudo raspi-config
# Interface Options -> SPI -> Enable
sudo reboot
```

### Instalar dependencias Python

```bash
pip install spidev RPi.GPIO
```

### Verificar conexión (debe detectar el chip)

```bash
cd pi
python3 -c "
from cc1101 import CC1101
r = CC1101()
r.open()
info = r.get_chip_info()
print(f'partnum=0x{info[\"partnum\"]:02X} version=0x{info[\"version\"]:02X}')
# Esperado: partnum=0x00 version=0x14  (CC1101 normal)
r.close()
"
```

---

## 3. Transmitir desde la Pi

```bash
# Transmisión básica GFSK (default)
python3 transmit.py "Hola desde Pi 5"

# OOK (más fácil de ver en SDR)
python3 transmit.py --mode ook "Hola OOK"

# FSK 38400 baud
python3 transmit.py --mode fsk --rate 38400 "Hola FSK"

# Repetir 10 veces con 1 segundo entre transmisiones
python3 transmit.py --repeat 10 --delay 1.0 "ping"

# Máxima potencia (+10 dBm)
python3 transmit.py --power 7 "TX potencia maxima"
```

### Modos de modulación

| Modo | Comando | Baud | Notas |
|------|---------|------|-------|
| GFSK | `--mode gfsk` | 4800 | Default, buena sensibilidad |
| OOK  | `--mode ook`  | 4800 | Más simple, fácil de ver en SDR |
| FSK  | `--mode fsk`  | 38400 | Alta velocidad |

---

## 4. Recepción Pi-a-Pi (opcional)

```bash
# Receptor en otra Pi (misma configuración de radio)
python3 receive.py

# OOK
python3 receive.py --mode ook

# Parar después de 5 paquetes
python3 receive.py --count 5
```

---

## 5. Desktop — RTL-SDR Setup (Windows)

### Driver RTL-SDR con Zadig

1. Conectar el dongle RTL-SDR al USB
2. Descargar Zadig: https://zadig.akeo.ie/
3. Options -> List All Devices
4. Seleccionar "Bulk-In, Interface (Interface 0)"
5. Seleccionar driver: **WinUSB** o **libusb-win32**
6. Click "Install Driver"

### Instalar dependencias Python (desktop)

```bash
pip install pyrtlsdr numpy scipy matplotlib
```

### Recibir el mensaje de la Pi

```bash
cd desktop

# GFSK 4800 baud (default, debe coincidir con el TX de la Pi)
python rtl_receiver.py

# OOK (si transmitiste con --mode ook)
python rtl_receiver.py --mode ook

# FSK 38400 baud
python rtl_receiver.py --mode fsk --rate 38400

# Escanear el espectro para ver si hay señal
python rtl_receiver.py --scan

# Verbose para debug
python rtl_receiver.py --verbose

# Parar después de recibir 3 paquetes
python rtl_receiver.py --count 3
```

---

## 6. Flujo completo de prueba

```
Desktop (RTL-SDR)          |  Raspberry Pi 5 (CC1101)
---------------------------|----------------------------
python rtl_receiver.py     |
Listening...               |  python transmit.py "Hola!"
                           |  TX #1: OK
[0.8s] *** PACKET #1 ***  |
  Text: 'Hola!'            |
```

### Si no detectas la señal:

1. **Escanear primero:** `python rtl_receiver.py --scan`
   - Debe aparecer un pico de energía cerca de 433.92 MHz cuando la Pi transmite
2. **Usar OOK:** es la modulación más simple y el SDR la ve más fácilmente
3. **Aumentar potencia en Pi:** `--power 7`
4. **Acercar antenas:** el RTL-SDR barato tiene sensibilidad limitada
5. **Ajustar frecuencia exacta:** el cristal del CC1101 chino puede tener
   error de ±50 kHz. Prueba `--freq 433.90` o `433.94`
6. **Verificar que SPI funciona:** ver sección 2, script de verificación

---

## 7. Opciones avanzadas del driver CC1101

```python
from cc1101 import CC1101, MOD_GFSK, MOD_OOK, MOD_4FSK

r = CC1101()
r.open()

# Configuración manual completa
r.reset()
r.set_frequency(433_920_000)       # 433.92 MHz
r.set_data_rate(9600)              # 9600 baud
r.set_modulation(MOD_GFSK)         # GFSK
r.set_rx_bandwidth(200_000)        # 200 kHz BW
r.set_deviation(38_000)            # ±38 kHz FSK deviation
r.set_sync_word(0xD3, 0x91)        # Sync word
r.set_packet_length_mode(1)        # Variable length
r.enable_crc(True)                 # CRC check
r.enable_whitening(False)          # Sin whitening
r.set_num_preamble(4)              # 4 bytes preamble
r.set_output_power(5)              # ~0 dBm
r.set_gdo0(0x06)                   # GDO0 = sync word detect
r.write_patable(CC1101.PA_TABLE_433)

# Dump todos los registros
regs = r.dump_registers()
for name, val in regs.items():
    print(f"{name}: 0x{val:02X}")

# Estado del chip
r.print_status()
```

---

## 8. Registros importantes del datasheet

| Registro | Función |
|----------|---------|
| FREQ2/1/0 | Frecuencia de portadora |
| MDMCFG4/3 | BW del receptor + data rate |
| MDMCFG2 | Modulación + modo sync word |
| MDMCFG1/0 | Preamble + channel spacing |
| DEVIATN | Desviación FSK/GFSK |
| PKTCTRL0/1 | Formato de paquete |
| PKTLEN | Longitud fija de paquete |
| SYNC1/0 | Sync word |
| ADDR | Dirección del nodo |
| AGCCTRL2/1/0 | Control automático de ganancia |
| FREND0 | PA table index + configuración |
| IOCFG0/2 | Función de pines GDO |
