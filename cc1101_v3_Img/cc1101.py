"""
CC1101 SPI driver for Raspberry Pi 5.
Covers all datasheet registers, OOK/FSK/GFSK/ASK modulation,
variable/fixed packet length, sync word, address filtering,
RSSI, LQI, FIFO management, and GDO pin config.

Wiring (default):
  CC1101 VCC  -> 3.3V
  CC1101 GND  -> GND
  CC1101 MOSI -> GPIO 10 (SPI0 MOSI)
  CC1101 MISO -> GPIO 9  (SPI0 MISO)
  CC1101 SCK  -> GPIO 11 (SPI0 CLK)
  CC1101 CSN  -> GPIO 8  (SPI0 CE0)
  CC1101 GDO0 -> GPIO 25 (configurable)
  CC1101 GDO2 -> GPIO 24 (configurable)

Install: pip install spidev RPi.GPIO
"""

import spidev
import RPi.GPIO as GPIO
import time
import struct

# ---------------------------------------------------------------------------
# Register addresses (from CC1101 datasheet)
# ---------------------------------------------------------------------------
IOCFG2   = 0x00
IOCFG1   = 0x01
IOCFG0   = 0x02
FIFOTHR  = 0x03
SYNC1    = 0x04
SYNC0    = 0x05
PKTLEN   = 0x06
PKTCTRL1 = 0x07
PKTCTRL0 = 0x08
ADDR     = 0x09
CHANNR   = 0x0A
FSCTRL1  = 0x0B
FSCTRL0  = 0x0C
FREQ2    = 0x0D
FREQ1    = 0x0E
FREQ0    = 0x0F
MDMCFG4  = 0x10
MDMCFG3  = 0x11
MDMCFG2  = 0x12
MDMCFG1  = 0x13
MDMCFG0  = 0x14
DEVIATN  = 0x15
MCSM2    = 0x16
MCSM1    = 0x17
MCSM0    = 0x18
FOCCFG   = 0x19
BSCFG    = 0x1A
AGCCTRL2 = 0x1B
AGCCTRL1 = 0x1C
AGCCTRL0 = 0x1D
WOREVT1  = 0x1E
WOREVT0  = 0x1F
WORCTRL  = 0x20
FREND1   = 0x21
FREND0   = 0x22
FSCAL3   = 0x23
FSCAL2   = 0x24
FSCAL1   = 0x25
FSCAL0   = 0x26
RCCTRL1  = 0x27
RCCTRL0  = 0x28
FSTEST   = 0x29
PTEST    = 0x2A
AGCTEST  = 0x2B
TEST2    = 0x2C
TEST1    = 0x2D
TEST0    = 0x2E

# Status registers (read with burst bit set, addr | 0xC0)
PARTNUM      = 0x30
VERSION      = 0x31
FREQEST      = 0x32
LQI_REG      = 0x33
RSSI_REG     = 0x34
MARCSTATE    = 0x35
WORTIME1     = 0x36
WORTIME0     = 0x37
PKTSTATUS    = 0x38
VCO_VC_DAC  = 0x39
TXBYTES      = 0x3A
RXBYTES      = 0x3B
RCCTRL1_STATUS = 0x3C
RCCTRL0_STATUS = 0x3D

# Command strobes
SRES   = 0x30
SFSTXON = 0x31
SXOFF  = 0x32
SCAL   = 0x33
SRX    = 0x34
STX    = 0x35
SIDLE  = 0x36
SAFC   = 0x37
SWOR   = 0x38
SPWD   = 0x39
SFRX   = 0x3A
SFTX   = 0x3B
SWORRST = 0x3C
SNOP   = 0x3D

# FIFO access
TXFIFO = 0x3F
RXFIFO = 0x3F

# SPI header bits
READ_BIT  = 0x80
BURST_BIT = 0x40

# MARCSTATE values
MARC_SLEEP    = 0x00
MARC_IDLE     = 0x01
MARC_XOFF     = 0x02
MARC_VCOON_MC = 0x03
MARC_REGON_MC = 0x04
MARC_MANCAL   = 0x05
MARC_VCOON    = 0x06
MARC_REGON    = 0x07
MARC_STARTCAL = 0x08
MARC_BWBOOST  = 0x09
MARC_FS_LOCK  = 0x0A
MARC_IFADCON  = 0x0B
MARC_ENDCAL   = 0x0C
MARC_RX       = 0x0D
MARC_RX_END   = 0x0E
MARC_RX_RST   = 0x0F
MARC_TXRX_SW  = 0x10
MARC_RXFIFO_OVERFLOW = 0x11
MARC_FSTXON   = 0x12
MARC_TX       = 0x13
MARC_TX_END   = 0x14
MARC_RXTX_SW  = 0x15
MARC_TXFIFO_UNDERFLOW = 0x16

# GDO signal options (common ones from datasheet Table 41)
GDO_RX_FIFO_THR       = 0x00  # Assert when RX FIFO >= threshold
GDO_RX_FIFO_FULL      = 0x01
GDO_TX_FIFO_THR       = 0x02  # Assert when TX FIFO <= threshold
GDO_TX_FIFO_EMPTY     = 0x03
GDO_RX_OVERFLOW       = 0x04
GDO_TX_UNDERFLOW      = 0x05
GDO_SYNC_WORD         = 0x06  # Assert on sync word, deassert on end of packet
GDO_PKT_RECEIVED      = 0x07  # Assert when packet received with no err
GDO_PREAMBLE_QUALITY  = 0x08
GDO_CCA               = 0x09  # Clear channel assessment
GDO_PLL_LOCK          = 0x0A
GDO_SERIAL_CLK        = 0x0B
GDO_SERIAL_SYNC_DATA  = 0x0C
GDO_SERIAL_DATA       = 0x0D
GDO_CARRIER_SENSE     = 0x0E
GDO_CRC_OK            = 0x0F
GDO_RX_HARD_DATA1     = 0x16
GDO_RX_HARD_DATA0     = 0x17
GDO_PA_PD             = 0x1B
GDO_LNA_PD            = 0x1C
GDO_RX_SYMBOL_TICK    = 0x1D
GDO_WOR_EVNT0         = 0x24
GDO_WOR_EVNT1         = 0x25
GDO_CLK_32K           = 0x27
GDO_CHIP_RDY          = 0x29
GDO_XOSC_STABLE       = 0x2B
GDO_HIGH_Z            = 0x2E
GDO_HW_TO_0           = 0x2F
GDO_CLK_XOSC_1        = 0x30
GDO_CLK_XOSC_1_5      = 0x31
GDO_CLK_XOSC_2        = 0x32
GDO_CLK_XOSC_3        = 0x33
GDO_CLK_XOSC_4        = 0x34
GDO_CLK_XOSC_6        = 0x35
GDO_CLK_XOSC_8        = 0x36
GDO_CLK_XOSC_12       = 0x37
GDO_CLK_XOSC_16       = 0x38
GDO_CLK_XOSC_24       = 0x39
GDO_CLK_XOSC_32       = 0x3A
GDO_CLK_XOSC_48       = 0x3B
GDO_CLK_XOSC_64       = 0x3C
GDO_CLK_XOSC_96       = 0x3D
GDO_CLK_XOSC_128      = 0x3E
GDO_CLK_XOSC_192      = 0x3F

# Modulation formats (MDMCFG2 bits [6:4])
MOD_2FSK  = 0x00
MOD_GFSK  = 0x01
MOD_OOK   = 0x03
MOD_4FSK  = 0x04
MOD_MSK   = 0x07

# Sync mode (MDMCFG2 bits [2:0])
SYNC_NONE        = 0x00
SYNC_15_16       = 0x01  # 15 of 16 sync bits detected
SYNC_16_16       = 0x02  # 16 of 16 sync bits
SYNC_30_32       = 0x03  # 30 of 32 sync bits (dual sync word)
SYNC_NONE_THRES  = 0x04  # No sync, carrier sense
SYNC_15_16_THRES = 0x05
SYNC_16_16_THRES = 0x06
SYNC_30_32_THRES = 0x07

# Packet length mode (PKTCTRL0 bits [1:0])
PKT_FIXED    = 0x00
PKT_VARIABLE = 0x01
PKT_INFINITE = 0x02


class CC1101:
    """Full-featured CC1101 driver."""

    # Default PA table for 433 MHz: index 0 = -30dBm, index 7 = +10dBm
    # Values from datasheet Table 39
    PA_TABLE_433 = [0x12, 0x0E, 0x1D, 0x34, 0x60, 0x84, 0xC8, 0xC0]

    def __init__(
        self,
        spi_bus: int = 0,
        spi_device: int = 0,
        spi_speed_hz: int = 5_000_000,
        gdo0_pin: int = 25,
        gdo2_pin: int = 24,
    ):
        self._spi_bus = spi_bus
        self._spi_device = spi_device
        self._spi_speed = spi_speed_hz
        self.gdo0_pin = gdo0_pin
        self.gdo2_pin = gdo2_pin
        self._spi = None

    # ------------------------------------------------------------------
    # Init / reset
    # ------------------------------------------------------------------
    def open(self):
        """Open SPI and reset the chip."""
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        # Liberar pines de una ejecución anterior que no hizo cleanup
        for pin in (self.gdo0_pin, self.gdo2_pin):
            try:
                GPIO.cleanup(pin)
            except Exception:
                pass
        GPIO.setup(self.gdo0_pin, GPIO.IN)
        GPIO.setup(self.gdo2_pin, GPIO.IN)

        self._spi = spidev.SpiDev()
        self._spi.open(self._spi_bus, self._spi_device)
        self._spi.max_speed_hz = self._spi_speed
        self._spi.mode = 0b00  # CPOL=0, CPHA=0

        self.reset()

    def close(self):
        if self._spi:
            self._spi.close()
            self._spi = None
        GPIO.cleanup()

    def reset(self):
        """Issue SRES strobe and wait for chip to settle."""
        self._strobe(SRES)
        time.sleep(0.01)

    # ------------------------------------------------------------------
    # SPI primitives
    # ------------------------------------------------------------------
    def _write_reg(self, addr: int, value: int):
        self._spi.xfer2([addr & 0x3F, value & 0xFF])

    def _read_reg(self, addr: int) -> int:
        result = self._spi.xfer2([addr | READ_BIT, 0x00])
        return result[1]

    def _write_burst(self, addr: int, data: list):
        self._spi.xfer2([addr | BURST_BIT] + [b & 0xFF for b in data])

    def _read_burst(self, addr: int, length: int) -> list:
        return self._spi.xfer2([addr | READ_BIT | BURST_BIT] + [0x00] * length)[1:]

    def _read_status(self, addr: int) -> int:
        result = self._spi.xfer2([addr | READ_BIT | BURST_BIT, 0x00])
        return result[1]

    def _strobe(self, cmd: int) -> int:
        result = self._spi.xfer2([cmd & 0x3F])
        return result[0]

    # ------------------------------------------------------------------
    # High-level register helpers
    # ------------------------------------------------------------------
    def write_register(self, addr: int, value: int):
        self._write_reg(addr, value)

    def read_register(self, addr: int) -> int:
        return self._read_reg(addr)

    def write_patable(self, table: list):
        """Write PA table (up to 8 bytes)."""
        self._write_burst(0x3E, table[:8])

    def read_patable(self) -> list:
        return self._read_burst(0x3E, 8)

    # ------------------------------------------------------------------
    # Configuration helpers
    # ------------------------------------------------------------------
    def set_frequency(self, freq_hz: float):
        """Set carrier frequency. Crystal = 26 MHz."""
        xtal = 26_000_000
        f_reg = int(round(freq_hz * (2**16) / xtal))
        self._write_reg(FREQ2, (f_reg >> 16) & 0xFF)
        self._write_reg(FREQ1, (f_reg >> 8) & 0xFF)
        self._write_reg(FREQ0, f_reg & 0xFF)

    def get_frequency(self) -> float:
        xtal = 26_000_000
        f2 = self._read_reg(FREQ2)
        f1 = self._read_reg(FREQ1)
        f0 = self._read_reg(FREQ0)
        f_reg = (f2 << 16) | (f1 << 8) | f0
        return f_reg * xtal / (2**16)

    def set_channel(self, channel: int):
        """Channel number 0-255. Actual freq = base + channel * channel_spacing."""
        self._write_reg(CHANNR, channel & 0xFF)

    def set_data_rate(self, baud: float):
        """
        Set symbol rate. Achievable range ~0.6 kBaud to ~500 kBaud.
        DRATE = (256 + DRATE_M) * 2^DRATE_E / 2^28 * Fxosc
        """
        xtal = 26_000_000
        for e in range(16):
            m = int(round(baud * (2**28) / (xtal * (2**e)) - 256))
            if 0 <= m <= 255:
                reg4 = (self._read_reg(MDMCFG4) & 0xF0) | (e & 0x0F)
                self._write_reg(MDMCFG4, reg4)
                self._write_reg(MDMCFG3, m & 0xFF)
                return
        raise ValueError(f"Cannot achieve data rate {baud} baud")

    def get_data_rate(self) -> float:
        xtal = 26_000_000
        e = self._read_reg(MDMCFG4) & 0x0F
        m = self._read_reg(MDMCFG3)
        return (256 + m) * (2**e) * xtal / (2**28)

    def set_rx_bandwidth(self, bw_hz: float):
        """Set receiver channel filter bandwidth."""
        xtal = 26_000_000
        best = None
        best_err = float("inf")
        for exp in range(4):
            for mant in range(4):
                bw = xtal / (8 * (4 + mant) * (2**exp))
                err = abs(bw - bw_hz)
                if err < best_err:
                    best_err = err
                    best = (exp, mant)
        exp, mant = best
        reg = (self._read_reg(MDMCFG4) & 0x0F) | ((mant << 6) | (exp << 4))
        self._write_reg(MDMCFG4, reg)

    def set_modulation(self, mod: int):
        """Set modulation: MOD_2FSK, MOD_GFSK, MOD_OOK, MOD_4FSK, MOD_MSK."""
        reg = self._read_reg(MDMCFG2)
        reg = (reg & 0x8F) | ((mod & 0x07) << 4)
        self._write_reg(MDMCFG2, reg)

    def set_sync_mode(self, mode: int):
        """Set sync word mode (SYNC_NONE ... SYNC_30_32_THRES)."""
        reg = self._read_reg(MDMCFG2)
        reg = (reg & 0xF8) | (mode & 0x07)
        self._write_reg(MDMCFG2, reg)

    def set_sync_word(self, sync1: int, sync0: int):
        """Set 2-byte sync word."""
        self._write_reg(SYNC1, sync1 & 0xFF)
        self._write_reg(SYNC0, sync0 & 0xFF)

    def set_packet_length(self, length: int):
        """Fixed packet length (1-255)."""
        self._write_reg(PKTLEN, length & 0xFF)

    def set_packet_length_mode(self, mode: int):
        """PKT_FIXED, PKT_VARIABLE, PKT_INFINITE."""
        reg = (self._read_reg(PKTCTRL0) & 0xFC) | (mode & 0x03)
        self._write_reg(PKTCTRL0, reg)

    def enable_crc(self, enable: bool = True):
        reg = self._read_reg(PKTCTRL0)
        if enable:
            reg |= 0x04
        else:
            reg &= ~0x04
        self._write_reg(PKTCTRL0, reg)

    def set_address(self, addr: int):
        self._write_reg(ADDR, addr & 0xFF)

    def set_address_check(self, mode: int):
        """
        0: no check, 1: check addr, 2: check addr + 0x00 broadcast,
        3: check addr + 0x00 + 0xFF broadcast
        """
        reg = (self._read_reg(PKTCTRL1) & 0xFC) | (mode & 0x03)
        self._write_reg(PKTCTRL1, reg)

    def enable_append_status(self, enable: bool = True):
        """Append RSSI + LQI/CRC_OK bytes to received packet."""
        reg = self._read_reg(PKTCTRL1)
        if enable:
            reg |= 0x04
        else:
            reg &= ~0x04
        self._write_reg(PKTCTRL1, reg)

    def set_deviation(self, deviation_hz: float):
        """Set FSK frequency deviation."""
        xtal = 26_000_000
        best = None
        best_err = float("inf")
        for e in range(8):
            for m in range(8):
                dev = xtal / (2**17) * (8 + m) * (2**e)
                err = abs(dev - deviation_hz)
                if err < best_err:
                    best_err = err
                    best = (e, m)
        e, m = best
        self._write_reg(DEVIATN, ((e & 0x07) << 4) | (m & 0x07))

    def get_deviation(self) -> float:
        xtal = 26_000_000
        reg = self._read_reg(DEVIATN)
        e = (reg >> 4) & 0x07
        m = reg & 0x07
        return xtal / (2**17) * (8 + m) * (2**e)

    def set_channel_spacing(self, spacing_hz: float):
        """Set channel spacing for multi-channel operation."""
        xtal = 26_000_000
        for e in range(4):
            m = int(round(spacing_hz * (2**18) / (xtal * (2**e)) - 256))
            if 0 <= m <= 255:
                reg = (self._read_reg(MDMCFG1) & 0xFC) | (e & 0x03)
                self._write_reg(MDMCFG1, reg)
                self._write_reg(MDMCFG0, m & 0xFF)
                return
        raise ValueError(f"Cannot achieve spacing {spacing_hz} Hz")

    def set_num_preamble(self, n: int):
        """
        Number of preamble bytes: 2,3,4,6,8,12,16,24.
        Encoded as 3-bit value in MDMCFG1[5:4].
        """
        mapping = {2: 0, 3: 1, 4: 2, 6: 3, 8: 4, 12: 5, 16: 6, 24: 7}
        if n not in mapping:
            raise ValueError(f"Invalid preamble count {n}, must be one of {list(mapping)}")
        reg = (self._read_reg(MDMCFG1) & 0x8F) | (mapping[n] << 4)
        self._write_reg(MDMCFG1, reg)

    def set_output_power(self, pa_index: int):
        """
        Select output power from the PA table (index 0-7).
        Typical 433 MHz: 0=-30dBm, 7=+10dBm.
        """
        if not 0 <= pa_index <= 7:
            raise ValueError("PA index must be 0-7")
        reg = (self._read_reg(FREND0) & 0xF8) | (pa_index & 0x07)
        self._write_reg(FREND0, reg)

    def set_gdo0(self, signal: int):
        self._write_reg(IOCFG0, signal & 0x3F)

    def set_gdo2(self, signal: int):
        self._write_reg(IOCFG2, signal & 0x3F)

    def set_rx_fifo_threshold(self, threshold: int):
        """
        RX FIFO threshold. 0=4 bytes, ... 14=60 bytes.
        GDO0 asserts when >= threshold bytes in RX FIFO.
        """
        reg = (self._read_reg(FIFOTHR) & 0xF0) | (threshold & 0x0F)
        self._write_reg(FIFOTHR, reg)

    def set_tx_fifo_threshold(self, threshold: int):
        reg = (self._read_reg(FIFOTHR) & 0x0F) | ((threshold & 0x0F) << 4)
        self._write_reg(FIFOTHR, reg)

    def calibrate(self):
        """Manual calibration (SCAL strobe). Chip must be in IDLE."""
        self.idle()
        self._strobe(SCAL)
        # Wait until calibration complete (MARCSTATE returns to IDLE)
        for _ in range(100):
            if self.get_marcstate() == MARC_IDLE:
                return
            time.sleep(0.001)
        raise TimeoutError("Calibration timed out")

    def enable_manchester(self, enable: bool = True):
        reg = self._read_reg(MDMCFG2)
        if enable:
            reg |= 0x08
        else:
            reg &= ~0x08
        self._write_reg(MDMCFG2, reg)

    def enable_fec(self, enable: bool = True):
        reg = self._read_reg(MDMCFG1)
        if enable:
            reg |= 0x80
        else:
            reg &= ~0x80
        self._write_reg(MDMCFG1, reg)

    def enable_whitening(self, enable: bool = True):
        """Data whitening (PN9 scrambling)."""
        reg = self._read_reg(PKTCTRL0)
        if enable:
            reg |= 0x40
        else:
            reg &= ~0x40
        self._write_reg(PKTCTRL0, reg)

    # ------------------------------------------------------------------
    # State machine control
    # ------------------------------------------------------------------
    def idle(self):
        self._strobe(SIDLE)
        self._wait_for_state(MARC_IDLE)

    def start_rx(self):
        self._strobe(SRX)

    def start_tx(self):
        self._strobe(STX)

    def flush_rx_fifo(self):
        self.idle()
        self._strobe(SFRX)

    def flush_tx_fifo(self):
        self.idle()
        self._strobe(SFTX)

    def power_down(self):
        self.idle()
        self._strobe(SPWD)

    def wakeup(self):
        self._strobe(SNOP)
        time.sleep(0.002)

    def get_marcstate(self) -> int:
        return self._read_status(MARCSTATE) & 0x1F

    def _wait_for_state(self, target: int, timeout: float = 1.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.get_marcstate() == target:
                return
            time.sleep(0.001)
        raise TimeoutError(f"Timeout waiting for MARCSTATE {target:#04x}")

    def get_chip_info(self) -> dict:
        return {
            "partnum": self._read_status(PARTNUM),
            "version": self._read_status(VERSION),
        }

    # ------------------------------------------------------------------
    # RSSI / LQI
    # ------------------------------------------------------------------
    def get_rssi_raw(self) -> int:
        return self._read_status(RSSI_REG)

    def get_rssi_dbm(self) -> float:
        """Convert raw RSSI byte to dBm per datasheet section 17.3."""
        raw = self.get_rssi_raw()
        if raw >= 128:
            return (raw - 256) / 2 - 74
        else:
            return raw / 2 - 74

    def get_lqi(self) -> int:
        """Lower is better quality (0=best, 127=worst)."""
        return self._read_status(LQI_REG) & 0x7F

    # ------------------------------------------------------------------
    # Transmit
    # ------------------------------------------------------------------
    def transmit(self, data: bytes, timeout: float = 2.0) -> bool:
        """
        Transmit data. Returns True on success.
        In variable-length mode the length byte is prepended automatically.
        In fixed-length mode data must match PKTLEN exactly.
        """
        pkt_mode = self._read_reg(PKTCTRL0) & 0x03
        if pkt_mode == PKT_VARIABLE:
            if len(data) > 63:
                raise ValueError("Variable-length packet max 63 bytes (single FIFO fill)")
            payload = bytes([len(data)]) + data
        else:
            payload = bytes(data)

        self.idle()
        self.flush_tx_fifo()
        self._write_burst(TXFIFO | BURST_BIT, list(payload))
        self.start_tx()

        # Wait until TX is done (MARCSTATE back to IDLE or RX)
        deadline = time.time() + timeout
        while time.time() < deadline:
            state = self.get_marcstate()
            if state in (MARC_IDLE, MARC_RX):
                return True
            if state == MARC_TXFIFO_UNDERFLOW:
                self.flush_tx_fifo()
                return False
            time.sleep(0.001)
        self.idle()
        return False

    # ------------------------------------------------------------------
    # Receive
    # ------------------------------------------------------------------
    def receive(self, timeout: float = 5.0) -> bytes | None:
        """
        Receive one packet. Blocks up to timeout seconds.
        Returns raw payload bytes or None on timeout/error.
        Strips appended status bytes if append_status is enabled.
        """
        self.idle()
        self.flush_rx_fifo()
        self.start_rx()

        deadline = time.time() + timeout
        while time.time() < deadline:
            state = self.get_marcstate()
            if state == MARC_RXFIFO_OVERFLOW:
                self.flush_rx_fifo()
                self.start_rx()
                time.sleep(0.001)
                continue
            rx_bytes = self._read_status(RXBYTES)
            if rx_bytes == 0:
                time.sleep(0.001)
                continue

            # Wait for packet to settle in FIFO
            time.sleep(0.005)
            rx_bytes = self._read_status(RXBYTES)
            if rx_bytes == 0:
                continue

            fifo = self._read_burst(RXFIFO | BURST_BIT, rx_bytes)

            pkt_mode = self._read_reg(PKTCTRL0) & 0x03
            append_status = bool(self._read_reg(PKTCTRL1) & 0x04)

            if pkt_mode == PKT_VARIABLE:
                if len(fifo) < 1:
                    continue
                pkt_len = fifo[0]
                if append_status:
                    payload = bytes(fifo[1:1 + pkt_len])
                else:
                    payload = bytes(fifo[1:1 + pkt_len])
            else:
                pkt_len = self._read_reg(PKTLEN)
                if append_status and len(fifo) >= pkt_len + 2:
                    payload = bytes(fifo[:pkt_len])
                else:
                    payload = bytes(fifo[:pkt_len])

            return payload

        self.idle()
        return None

    def receive_with_status(self, timeout: float = 5.0):
        """
        Like receive() but also returns (payload, rssi_dbm, lqi, crc_ok).
        Requires append_status = True (enabled by default in configure_*).
        """
        self.idle()
        self.flush_rx_fifo()
        self.start_rx()

        deadline = time.time() + timeout
        while time.time() < deadline:
            state = self.get_marcstate()
            if state == MARC_RXFIFO_OVERFLOW:
                self.flush_rx_fifo()
                self.start_rx()
                time.sleep(0.001)
                continue
            rx_bytes = self._read_status(RXBYTES)
            if rx_bytes == 0:
                time.sleep(0.001)
                continue

            time.sleep(0.005)
            rx_bytes = self._read_status(RXBYTES)
            if rx_bytes == 0:
                continue

            fifo = self._read_burst(RXFIFO | BURST_BIT, rx_bytes)

            pkt_mode = self._read_reg(PKTCTRL0) & 0x03
            if pkt_mode == PKT_VARIABLE:
                if len(fifo) < 3:
                    continue
                pkt_len = fifo[0]
                payload = bytes(fifo[1:1 + pkt_len])
                status_off = 1 + pkt_len
            else:
                pkt_len = self._read_reg(PKTLEN)
                payload = bytes(fifo[:pkt_len])
                status_off = pkt_len

            if len(fifo) >= status_off + 2:
                rssi_raw = fifo[status_off]
                lqi_crc = fifo[status_off + 1]
                rssi = (rssi_raw - 256) / 2 - 74 if rssi_raw >= 128 else rssi_raw / 2 - 74
                lqi = lqi_crc & 0x7F
                crc_ok = bool(lqi_crc & 0x80)
                return payload, rssi, lqi, crc_ok

            return payload, None, None, None

        self.idle()
        return None, None, None, None

    # ------------------------------------------------------------------
    # Preset configurations
    # ------------------------------------------------------------------
    def configure_433mhz_gfsk_4800(self):
        """
        Preset: 433.92 MHz, GFSK, 4800 baud, ±38 kHz deviation,
        200 kHz RX BW, 16/16 sync word, variable length, CRC enabled.
        Good general-purpose config compatible with many 433 MHz devices.
        """
        self.reset()

        # Frequency
        self.set_frequency(433_920_000)

        # RX bandwidth ~200 kHz, data rate 4800 baud
        self._write_reg(MDMCFG4, 0xC7)  # BW=200 kHz, DRATE_E=7 => 4800 baud
        self._write_reg(MDMCFG3, 0x83)  # DRATE_M=131 => 4797 baud

        # GFSK, 16/16 sync, no manchester, no FEC
        self._write_reg(MDMCFG2, 0x13)

        # 4 preamble bytes, no FEC
        self._write_reg(MDMCFG1, 0x22)

        # Channel spacing 200 kHz
        self._write_reg(MDMCFG0, 0xF8)

        # Deviation ±38 kHz
        self._write_reg(DEVIATN, 0x35)

        # IF frequency 310 kHz
        self._write_reg(FSCTRL1, 0x06)
        self._write_reg(FSCTRL0, 0x00)

        # Variable length, CRC enabled, whitening off
        self._write_reg(PKTCTRL0, 0x05)

        # No address check, append status on
        self._write_reg(PKTCTRL1, 0x04)

        # FIFO threshold: TX<=33, RX>=32
        self._write_reg(FIFOTHR, 0x47)

        # Sync word
        self.set_sync_word(0xD3, 0x91)

        # AGC
        self._write_reg(AGCCTRL2, 0x43)
        self._write_reg(AGCCTRL1, 0x40)
        self._write_reg(AGCCTRL0, 0x91)

        # Freq offset compensation
        self._write_reg(FOCCFG, 0x1D)
        self._write_reg(BSCFG, 0x1C)

        # Main state machine: auto-cal after IDLE->RX/TX, stay in RX after RX
        self._write_reg(MCSM0, 0x18)
        self._write_reg(MCSM1, 0x3F)

        # Front-end config
        self._write_reg(FREND1, 0xB6)
        self._write_reg(FREND0, 0x10)

        # Frequency synthesizer calibration
        self._write_reg(FSCAL3, 0xEA)
        self._write_reg(FSCAL2, 0x2A)
        self._write_reg(FSCAL1, 0x00)
        self._write_reg(FSCAL0, 0x1F)

        # Test registers
        self._write_reg(TEST2, 0x81)
        self._write_reg(TEST1, 0x35)
        self._write_reg(TEST0, 0x09)

        # GDO0 = packet received OK, GDO2 = sync word
        self._write_reg(IOCFG0, GDO_PKT_RECEIVED)
        self._write_reg(IOCFG2, GDO_SYNC_WORD)

        # PA table: 0 dBm by default
        self.write_patable(self.PA_TABLE_433)
        self.set_output_power(5)  # ~0 dBm

    def configure_433mhz_ook(self, data_rate_baud: float = 4800):
        """
        Preset: 433.92 MHz, OOK modulation.
        Useful for compatibility with simple remote-control devices
        and for clear SDR reception (OOK is very easy to demodulate).
        """
        self.reset()

        self.set_frequency(433_920_000)

        # RX bandwidth ~100 kHz
        self._write_reg(MDMCFG4, 0xC6)
        # Data rate
        self.set_data_rate(data_rate_baud)

        # OOK, 16/16 sync word
        self._write_reg(MDMCFG2, 0x32)  # OOK, 16/16 sync

        self._write_reg(MDMCFG1, 0x22)
        self._write_reg(MDMCFG0, 0xF8)
        self._write_reg(FSCTRL1, 0x06)
        self._write_reg(FSCTRL0, 0x00)

        # Variable length, CRC enabled
        self._write_reg(PKTCTRL0, 0x05)
        self._write_reg(PKTCTRL1, 0x04)

        self.set_sync_word(0xD3, 0x91)
        self._write_reg(FIFOTHR, 0x47)

        # OOK AGC
        self._write_reg(AGCCTRL2, 0xC7)
        self._write_reg(AGCCTRL1, 0x00)
        self._write_reg(AGCCTRL0, 0xB2)

        self._write_reg(FOCCFG, 0x1D)
        self._write_reg(BSCFG, 0x1C)
        self._write_reg(MCSM0, 0x18)
        self._write_reg(MCSM1, 0x3F)

        # For OOK: PA table entry 0 = off (0x00), entry 1 = on (+10 dBm)
        ook_pa = [0x00, 0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        self.write_patable(ook_pa)
        # FREND0: use PA table entry based on data bit (OOK)
        self._write_reg(FREND0, 0x11)

        self._write_reg(FSCAL3, 0xEA)
        self._write_reg(FSCAL2, 0x2A)
        self._write_reg(FSCAL1, 0x00)
        self._write_reg(FSCAL0, 0x1F)
        self._write_reg(TEST2, 0x81)
        self._write_reg(TEST1, 0x35)
        self._write_reg(TEST0, 0x09)

        self._write_reg(IOCFG0, GDO_PKT_RECEIVED)
        self._write_reg(IOCFG2, GDO_SYNC_WORD)

    def configure_433mhz_fsk_38k4(self):
        """
        Preset: 433.92 MHz, 2-FSK, 38400 baud, ±20 kHz deviation.
        Higher data rate for faster transfers.
        """
        self.reset()

        self.set_frequency(433_920_000)

        self._write_reg(MDMCFG4, 0x6A)  # BW=325 kHz, DRATE_E=10
        self._write_reg(MDMCFG3, 0x83)  # 38.4 kBaud

        # 2-FSK, 16/16 sync word
        self._write_reg(MDMCFG2, 0x03)
        self._write_reg(MDMCFG1, 0x22)
        self._write_reg(MDMCFG0, 0xF8)

        # Deviation ±20 kHz
        self._write_reg(DEVIATN, 0x34)

        self._write_reg(FSCTRL1, 0x08)
        self._write_reg(FSCTRL0, 0x00)

        self._write_reg(PKTCTRL0, 0x05)
        self._write_reg(PKTCTRL1, 0x04)

        self.set_sync_word(0xD3, 0x91)
        self._write_reg(FIFOTHR, 0x47)

        self._write_reg(AGCCTRL2, 0x43)
        self._write_reg(AGCCTRL1, 0x49)
        self._write_reg(AGCCTRL0, 0x91)

        self._write_reg(FOCCFG, 0x1D)
        self._write_reg(BSCFG, 0x6C)
        self._write_reg(MCSM0, 0x18)
        self._write_reg(MCSM1, 0x3F)
        self._write_reg(FREND1, 0xB6)
        self._write_reg(FREND0, 0x10)

        self._write_reg(FSCAL3, 0xEA)
        self._write_reg(FSCAL2, 0x2A)
        self._write_reg(FSCAL1, 0x00)
        self._write_reg(FSCAL0, 0x1F)
        self._write_reg(TEST2, 0x81)
        self._write_reg(TEST1, 0x35)
        self._write_reg(TEST0, 0x09)

        self.write_patable(self.PA_TABLE_433)
        self.set_output_power(7)  # Max power

        self._write_reg(IOCFG0, GDO_PKT_RECEIVED)
        self._write_reg(IOCFG2, GDO_SYNC_WORD)

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------
    def dump_registers(self) -> dict:
        """Read all configuration registers and return as dict."""
        names = [
            "IOCFG2", "IOCFG1", "IOCFG0", "FIFOTHR", "SYNC1", "SYNC0",
            "PKTLEN", "PKTCTRL1", "PKTCTRL0", "ADDR", "CHANNR", "FSCTRL1",
            "FSCTRL0", "FREQ2", "FREQ1", "FREQ0", "MDMCFG4", "MDMCFG3",
            "MDMCFG2", "MDMCFG1", "MDMCFG0", "DEVIATN", "MCSM2", "MCSM1",
            "MCSM0", "FOCCFG", "BSCFG", "AGCCTRL2", "AGCCTRL1", "AGCCTRL0",
            "WOREVT1", "WOREVT0", "WORCTRL", "FREND1", "FREND0", "FSCAL3",
            "FSCAL2", "FSCAL1", "FSCAL0", "RCCTRL1", "RCCTRL0", "FSTEST",
            "PTEST", "AGCTEST", "TEST2", "TEST1", "TEST0",
        ]
        regs = {}
        for i, name in enumerate(names):
            regs[name] = self._read_reg(i)
        return regs

    def print_status(self):
        info = self.get_chip_info()
        print(f"CC1101 partnum=0x{info['partnum']:02X} version=0x{info['version']:02X}")
        print(f"Frequency:  {self.get_frequency()/1e6:.4f} MHz")
        print(f"Data rate:  {self.get_data_rate()/1e3:.3f} kBaud")
        print(f"Deviation:  {self.get_deviation()/1e3:.1f} kHz")
        print(f"RSSI:       {self.get_rssi_dbm():.1f} dBm")
        print(f"LQI:        {self.get_lqi()}")
        marc = self.get_marcstate()
        print(f"MARCSTATE:  0x{marc:02X}")
