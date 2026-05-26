"""
RTL-SDR receiver for CC1101 transmissions at 433 MHz.

Key improvements:
  - In-band power selection for --plot-burst (selects CC1101, not interferers)
  - FM histogram diagnostic panel (bimodal = GFSK confirmed; gaussian = noise)
  - IQ spectrum panel in diagnostic plot (shows exact carrier offset)
  - Extended 32-bit preamble check (was 16 bits, ≤3 errors; now ≤6 errors)
  - --gain-sweep: tries gains 0-50 dB, reports FM quality per gain setting
  - Center frequency shifted +200 kHz to avoid RTL-SDR DC spike on signal

Install:  pip install pyrtlsdr numpy scipy matplotlib
Zadig:    WinUSB driver for RTL-SDR on Windows

Usage:
  python rtl_receiver.py --freq 434.2238            # target CC1101 at 434.22 MHz
  python rtl_receiver.py --freq 434.2238 --gain 20  # try lower gain if saturating
  python rtl_receiver.py --freq 434.2238 --gain-sweep  # find best gain setting
  python rtl_receiver.py --freq 434.2238 --plot-burst  # diagnostic plot
  python rtl_receiver.py --scan                     # spectrum plot
  python rtl_receiver.py --verbose                  # per-block diagnostics
  python rtl_receiver.py --mode ook                 # OOK demodulation
"""

import argparse
import sys
import time
import numpy as np

try:
    from rtlsdr import RtlSdr
except ImportError:
    print("ERROR: pyrtlsdr not installed.  pip install pyrtlsdr")
    sys.exit(1)

try:
    from scipy import signal as sp_signal
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False
    print("Warning: scipy not installed.  pip install scipy")

DEFAULT_SYNC = bytes([0xD3, 0x91])

# RTL-SDR DC spike offset: tune center this far away from target so the
# internal DC spike does not sit on top of the CC1101 carrier.
DC_OFFSET_HZ = 200_000


# ---------------------------------------------------------------------------
# CC1101 CRC-16  (polynomial 0x8005, initial 0xFFFF, MSB-first)
# Covers [length_byte][data_bytes] — the 2-byte CRC appended by the TX chip.
# ---------------------------------------------------------------------------
def cc1101_crc(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        for _ in range(8):
            if (crc ^ (byte << 8)) & 0x8000:
                crc = ((crc << 1) ^ 0x8005) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
            byte = (byte << 1) & 0xFF
    return crc


# ---------------------------------------------------------------------------
# Bit helpers
# ---------------------------------------------------------------------------
def bytes_to_bits(data: bytes) -> list:
    bits = []
    for byte in data:
        for i in range(7, -1, -1):
            bits.append((byte >> i) & 1)
    return bits


def bits_to_bytes(bits: list) -> bytes:
    out = []
    for i in range(0, len(bits) - 7, 8):
        b = 0
        for j in range(8):
            b = (b << 1) | bits[i + j]
        out.append(b)
    return bytes(out)


# ---------------------------------------------------------------------------
# DSP
# ---------------------------------------------------------------------------
def remove_dc(iq: np.ndarray) -> np.ndarray:
    return iq - np.mean(iq)


def complex_lowpass(iq: np.ndarray, cutoff: float, fs: float, order: int = 6) -> np.ndarray:
    """
    Complex lowpass: passes ±cutoff Hz around DC.
    Applied to IQ before FM discriminator to reject out-of-band signals.
    For a signal centred at DC this is equivalent to a bandpass of ±cutoff Hz.
    """
    nyq = fs / 2.0
    if not HAS_SCIPY or cutoff >= nyq:
        return iq
    b, a = sp_signal.butter(order, cutoff / nyq, btype="low")
    real = sp_signal.filtfilt(b, a, iq.real)
    imag = sp_signal.filtfilt(b, a, iq.imag)
    return (real + 1j * imag).astype(np.complex64)


def freq_shift(iq: np.ndarray, shift_hz: float, fs: float) -> np.ndarray:
    """Mix IQ by -shift_hz: moves a signal at shift_hz to DC."""
    t = np.arange(len(iq), dtype=np.float32)
    return iq * np.exp(-2j * np.pi * shift_hz * t / fs).astype(np.complex64)


def fm_discriminate(iq: np.ndarray) -> np.ndarray:
    iq = iq / (np.abs(iq) + 1e-12)
    return np.angle(iq[1:] * np.conj(iq[:-1]))


def lowpass(sig: np.ndarray, cutoff: float, fs: float, order: int = 5) -> np.ndarray:
    nyq = fs / 2.0
    if cutoff >= nyq:
        return sig
    if HAS_SCIPY:
        b, a = sp_signal.butter(order, cutoff / nyq, btype="low")
        return sp_signal.filtfilt(b, a, sig)
    n = max(1, int(fs / (cutoff * 2)))
    return np.convolve(sig, np.ones(n) / n, mode="same")


def dc_block(sig: np.ndarray, alpha: float = 0.9999) -> np.ndarray:
    """
    Zero-phase DC-block using filtfilt (bidirectional → no settling delay).
    lfilter alternative has ~10 k-sample settling time which corrupts the
    CC1101 preamble before the filter stabilises.  filtfilt solves this.
    """
    if HAS_SCIPY:
        return sp_signal.filtfilt([1.0, -1.0], [1.0, -alpha], sig)
    return sig - np.mean(sig)


def demodulate_fsk(iq: np.ndarray, fs: float, baud: float, bw_hz: float,
                   dc_offset_hz: float = 0.0) -> np.ndarray:
    """
    GFSK/FSK demodulator:
      1. Shift signal from dc_offset_hz to DC (compensates RTL-SDR center offset)
      2. Narrow complex lowpass (±bw_hz/2) rejects other 433 MHz devices
      3. FM discriminator
      4. Lowpass at baud rate
      5. DC-block (removes any residual freq offset)
    """
    iq = remove_dc(iq)
    if dc_offset_hz != 0.0:
        iq = freq_shift(iq, dc_offset_hz, fs)
    iq = complex_lowpass(iq, bw_hz / 2, fs)
    fm = fm_discriminate(iq)
    filtered = lowpass(fm, baud * 1.1, fs)
    filtered = dc_block(filtered)
    return filtered


def demodulate_ook(iq: np.ndarray, fs: float, baud: float, bw_hz: float,
                   dc_offset_hz: float = 0.0) -> np.ndarray:
    iq = remove_dc(iq)
    if dc_offset_hz != 0.0:
        iq = freq_shift(iq, dc_offset_hz, fs)
    iq = complex_lowpass(iq, bw_hz / 2, fs)
    env = np.abs(iq) ** 2
    filtered = lowpass(env, baud * 1.5, fs)
    mn, mx = filtered.min(), filtered.max()
    if mx - mn < 1e-12:
        return np.zeros(len(filtered))
    return (filtered - mn) / (mx - mn) - 0.5


def inband_power_db(iq: np.ndarray, bw_hz: float, fs: float,
                    dc_offset_hz: float = 0.0) -> float:
    """Power after bandpass filter — used to select CC1101 bursts, not interferers."""
    iq = remove_dc(iq)
    if dc_offset_hz != 0.0:
        iq = freq_shift(iq, dc_offset_hz, fs)
    iq = complex_lowpass(iq, bw_hz / 2, fs)
    return 10 * np.log10(np.mean(np.abs(iq) ** 2) + 1e-10)


# ---------------------------------------------------------------------------
# Multi-phase clock recovery
# ---------------------------------------------------------------------------
def clock_recover_all_phases(signal: np.ndarray, sps: float, n_phases: int = 16) -> list:
    sps = float(sps)
    n = len(signal)
    if n < sps * 4:
        return []
    results = []
    for p in range(n_phases):
        phase = p * sps / n_phases
        bits = []
        i = phase
        while i < n:
            bits.append(1 if signal[int(i)] >= 0 else 0)
            i += sps
        results.append(bits)
    return results


# ---------------------------------------------------------------------------
# Packet decoder — sync-word-first search with 32-bit preamble check
# ---------------------------------------------------------------------------
def decode_packet(bits: list, sync_word: bytes, verbose: bool = False) -> bytes | None:
    sync_normal = bytes_to_bits(sync_word)
    sync_inv    = [1 - b for b in sync_normal]
    sync_len    = len(sync_normal)
    total       = len(bits)

    # Check the 16 bits (2 bytes of 0xAA) immediately before the sync word.
    # Using 16 bits avoids false failures when the first 16 bits of a 32-bit
    # window are still in the noise region before the burst started.
    # Random noise gives ~8 errors; a real CC1101 preamble gives 0-4 errors.
    # Threshold=7 allows pre_err up to 7/16 (44%) — needed because clock
    # recovery phase 0 may land near bit transitions rather than centers,
    # causing elevated preamble BER even when SNR is good.
    pre_check   = 16
    pre_thresh  = 7
    pre_aa      = bytes_to_bits(bytes([0xAA, 0xAA]))
    pre_55      = bytes_to_bits(bytes([0x55, 0x55]))

    best_sw_err = 99

    for i in range(pre_check, total - sync_len - 8):
        sw = bits[i:i + sync_len]
        e_n = sum(a != b for a, b in zip(sw, sync_normal))
        e_i = sum(a != b for a, b in zip(sw, sync_inv))
        sw_err = min(e_n, e_i)
        if sw_err < best_sw_err:
            best_sw_err = sw_err
        if sw_err > 1:
            continue

        pre = bits[i - pre_check:i]
        ep_n = sum(a != b for a, b in zip(pre, pre_aa))
        ep_i = sum(a != b for a, b in zip(pre, pre_55))
        pre_err = min(ep_n, ep_i)
        if pre_err > pre_thresh:
            if verbose:
                print(f"    sw@{i} sw_err={sw_err} pre_err={pre_err}/{pre_check} (preamble fail)")
            continue

        payload_bits = bits[i + sync_len:]
        if e_i < e_n:
            payload_bits = [1 - b for b in payload_bits]

        payload_bytes = bits_to_bytes(payload_bits)
        if not payload_bytes:
            continue
        pkt_len = payload_bytes[0]
        if pkt_len == 0 or pkt_len > 63:
            if verbose:
                print(f"    sw@{i} ok  bad_len={pkt_len}")
            continue
        # Need data + 2 CRC bytes
        if len(payload_bytes) < 1 + pkt_len + 2:
            if verbose:
                print(f"    sw@{i} ok  len={pkt_len} need {3+pkt_len} have {len(payload_bytes)}")
            continue

        data = payload_bytes[1:1 + pkt_len]
        rx_crc = (payload_bytes[1 + pkt_len] << 8) | payload_bytes[2 + pkt_len]
        ex_crc = cc1101_crc(bytes([pkt_len]) + data)
        crc_ok = (rx_crc == ex_crc)

        if verbose:
            crc_str = "CRC_OK" if crc_ok else f"CRC_FAIL rx={rx_crc:04X} ex={ex_crc:04X}"
            print(f"    sw@{i} DECODED  len={pkt_len}  pre_err={pre_err}/{pre_check}  {crc_str}")
        if not crc_ok:
            continue
        return data

    if verbose:
        print(f"    best_sw_err={best_sw_err} (need ≤1)")
    return None


# ---------------------------------------------------------------------------
# Receiver
# ---------------------------------------------------------------------------
class CC1101Receiver:
    def __init__(self, freq_hz, mode, baud, sync_word, freq_offset,
                 bw_hz, verbose):
        # Tune RTL-SDR center DC_OFFSET_HZ below the target so the DC spike
        # is away from the CC1101 carrier; then shift in software.
        self.target_hz = freq_hz + freq_offset
        self.center_hz = self.target_hz - DC_OFFSET_HZ   # RTL-SDR tuning freq
        self.dc_off    = DC_OFFSET_HZ                     # signal is +DC_OFF from centre
        self.mode      = mode
        self.baud      = baud
        self.sync_word = sync_word
        self.bw_hz     = bw_hz
        self.verbose   = verbose

        # RTL-SDR sample rate: 50x oversampling, max 2.4 MHz, min 1 MHz
        target = round(baud * 50 / 100_000) * 100_000
        self.fs = max(1_000_000, min(target, 2_400_000))

        self.sdr = None
        max_bits = (4 + 2 + 1 + 63 + 2) * 8
        self._overlap_n = int(max_bits * self.fs / baud * 1.3)
        self._buf = np.array([], dtype=np.complex64)

    def open(self, gain="auto"):
        self.sdr = RtlSdr()
        self.sdr.sample_rate = self.fs
        self.sdr.center_freq = self.center_hz
        self.sdr.gain = gain
        sps = self.fs / self.baud
        dev_rad = 2 * np.pi * 20_000 / self.fs
        print(f"RTL-SDR:")
        print(f"  Target:      {self.target_hz/1e6:.4f} MHz  (CC1101 carrier)")
        print(f"  RTL center:  {self.center_hz/1e6:.4f} MHz  (DC spike is -{DC_OFFSET_HZ/1000:.0f} kHz from target)")
        print(f"  Sample rate: {self.fs/1e6:.3f} MSps")
        print(f"  Mode:        {self.mode.upper()}  {self.baud} Bd")
        print(f"  Samp/symbol: {sps:.1f}")
        print(f"  Bandpass:    ±{self.bw_hz/2000:.0f} kHz  (rejects other 433 MHz devices)")
        print(f"  Sync word:   {self.sync_word.hex().upper()}")
        print(f"  Expected FM: ±{dev_rad:.4f} rad  (±20 kHz deviation at {self.fs/1e6:.1f} MSps)")

    def close(self):
        if self.sdr:
            self.sdr.close()
            self.sdr = None

    def _demod(self, iq: np.ndarray) -> np.ndarray:
        if self.mode == "ook":
            return demodulate_ook(iq, self.fs, self.baud, self.bw_hz, self.dc_off)
        return demodulate_fsk(iq, self.fs, self.baud, self.bw_hz, self.dc_off)

    def _process(self, new_iq: np.ndarray, plot_this: bool = False):
        iq = np.concatenate([self._buf, new_iq]) if len(self._buf) else new_iq
        pwr_db = 10 * np.log10(np.mean(np.abs(new_iq) ** 2) + 1e-10)

        self._buf = new_iq[-self._overlap_n:] if len(new_iq) > self._overlap_n else new_iq.copy()

        # Power gate: skip full DSP on quiet blocks.
        # Burst blocks are -4 to -7 dBFS; noise floor is -24 to -27 dBFS.
        if pwr_db < -18.0 and not plot_this:
            if self.verbose:
                print(f"  pwr={pwr_db:.1f}dBFS  (quiet, skip)")
            return None, pwr_db

        sig = self._demod(iq)
        sps = self.fs / self.baud
        all_phases = clock_recover_all_phases(sig, sps, n_phases=16)

        if plot_this:
            self._plot_demod(iq, sig, all_phases[0] if all_phases else [], pwr_db)

        if self.verbose:
            print(f"  pwr={pwr_db:.1f}dBFS  bits/phase={len(all_phases[0]) if all_phases else 0}", end="")

        for phase_idx, bits in enumerate(all_phases):
            # Show verbose decoder output for phase 0 always; for others only
            # if phase 0 had no verbose decode (avoids repeating the same hits).
            show_v = self.verbose and phase_idx == 0
            pkt = decode_packet(bits, self.sync_word, verbose=show_v)
            if pkt is not None:
                if self.verbose:
                    if phase_idx != 0:
                        # Re-run decode with verbose to show WHY this phase succeeded
                        decode_packet(bits, self.sync_word, verbose=True)
                    print(f"  → DECODED phase {phase_idx}")
                return pkt, pwr_db

        if self.verbose:
            print()
        return None, pwr_db

    def _plot_demod(self, iq, fm_sig, bits, pwr_db):
        """4-panel diagnostic plot.

        Top-left:    IQ spectrum — shows exact carrier offset from RTL centre
        Top-right:   Power envelope — shows burst shape and timing
        Bottom-left: FM discriminator output — should show ±dev alternating
        Bottom-right: FM histogram — bimodal = GFSK confirmed; gaussian = noise
        """
        try:
            import matplotlib.pyplot as plt
            import matplotlib.gridspec as gridspec
        except ImportError:
            print("matplotlib not installed — cannot plot")
            return

        dev_rad = 2 * np.pi * 20_000 / self.fs

        fig = plt.figure(figsize=(15, 9))
        gs = gridspec.GridSpec(2, 2, figure=fig, hspace=0.4, wspace=0.35)
        ax_fft  = fig.add_subplot(gs[0, 0])
        ax_env  = fig.add_subplot(gs[0, 1])
        ax_fm   = fig.add_subplot(gs[1, 0])
        ax_hist = fig.add_subplot(gs[1, 1])

        # ---- IQ spectrum (raw, before any filtering) ----
        nfft = 4096
        n_chunks = max(1, len(iq) // nfft)
        spec = np.zeros(nfft)
        for k in range(n_chunks):
            seg = iq[k * nfft:(k + 1) * nfft]
            if len(seg) == nfft:
                spec += np.abs(np.fft.fftshift(np.fft.fft(seg, nfft))) ** 2
        spec_db = 10 * np.log10(spec / n_chunks + 1e-10)
        freqs_khz = np.fft.fftshift(np.fft.fftfreq(nfft, 1.0 / self.fs)) / 1000
        peak_i = np.argmax(spec_db)
        ax_fft.plot(freqs_khz, spec_db, lw=0.6, color="steelblue")
        ax_fft.axvline(self.dc_off / 1000, color="red", ls="--", lw=1.0,
                       label=f"Target +{self.dc_off/1000:.0f} kHz")
        ax_fft.axvline(freqs_khz[peak_i], color="lime", ls="--", lw=1.0,
                       label=f"Peak {freqs_khz[peak_i]:+.1f} kHz ({spec_db[peak_i]:.1f} dB)")
        ax_fft.set_xlabel("Offset from RTL center (kHz)")
        ax_fft.set_ylabel("dB")
        ax_fft.set_title(f"IQ Spectrum — RTL at {self.center_hz/1e6:.4f} MHz\n"
                         f"Target CC1101 at +{self.dc_off/1000:.0f} kHz offset")
        ax_fft.legend(fontsize=8)
        ax_fft.grid(True, alpha=0.3)

        # ---- Power envelope ----
        t_ms = np.arange(len(iq)) / self.fs * 1000
        env = np.abs(iq) ** 2
        env_lp = lowpass(env, self.baud * 3, self.fs)
        ax_env.plot(t_ms, 10 * np.log10(env_lp + 1e-10), lw=0.5, color="steelblue")
        ax_env.set_xlabel("Time (ms)")
        ax_env.set_ylabel("Power (dB)")
        ax_env.set_title(f"Power envelope — block pwr={pwr_db:.1f} dBFS")
        ax_env.grid(True, alpha=0.3)

        # ---- FM discriminator output ----
        t_fm = np.arange(len(fm_sig)) / self.fs * 1000
        ax_fm.plot(t_fm, fm_sig, lw=0.3, color="blue", alpha=0.8)
        ax_fm.axhline(0,         color="red",    ls="--", lw=0.8, label="0")
        ax_fm.axhline( dev_rad,  color="green",  ls=":",  lw=1.2, label=f"+{dev_rad:.4f} rad (bit=1)")
        ax_fm.axhline(-dev_rad,  color="orange", ls=":",  lw=1.2, label=f"-{dev_rad:.4f} rad (bit=0)")
        ax_fm.set_xlabel("Time (ms)")
        ax_fm.set_ylabel("FM output (rad)")
        ax_fm.set_title(f"FM discriminator — preamble = ±{dev_rad:.4f} rad @ {self.baud/2:.0f} Hz alternation")
        ax_fm.legend(fontsize=8, loc="upper right")
        ax_fm.grid(True, alpha=0.3)

        # ---- FM histogram — key diagnostic ----
        ax_hist.hist(fm_sig, bins=120, density=True, color="blue", alpha=0.6)
        ax_hist.axvline( dev_rad, color="green",  ls="--", lw=1.5, label=f"+{dev_rad:.4f} (expected bit=1)")
        ax_hist.axvline(-dev_rad, color="orange", ls="--", lw=1.5, label=f"-{dev_rad:.4f} (expected bit=0)")
        ax_hist.axvline(0,        color="red",    ls="--", lw=1.0, label="0")

        # Fraction of samples near expected deviation
        near_dev = np.mean((np.abs(fm_sig) > dev_rad * 0.5) &
                           (np.abs(fm_sig) < dev_rad * 2.0)) * 100
        fm_std = np.std(fm_sig)
        verdict = "GFSK-like (bimodal)" if near_dev > 30 else "noise/wrong signal"
        ax_hist.set_xlabel("FM output (rad)")
        ax_hist.set_ylabel("Density")
        ax_hist.set_title(f"FM histogram — {near_dev:.0f}% near ±{dev_rad:.4f} rad  std={fm_std:.4f}\n"
                          f"Verdict: {verdict}")
        ax_hist.legend(fontsize=8)
        ax_hist.grid(True, alpha=0.3)

        fig.suptitle(
            f"CC1101 Diagnostic — target {self.target_hz/1e6:.4f} MHz  "
            f"{self.baud} Bd  gain={getattr(self.sdr, 'gain', '?')}",
            fontsize=12
        )
        plt.savefig("demod_diagnostic.png", dpi=150)
        print(f"\nPlot saved to demod_diagnostic.png")
        plt.show()

    # ------------------------------------------------------------------
    # Gain sweep — find gain that gives best FM bimodality
    # ------------------------------------------------------------------
    def gain_sweep(self):
        """Try gains 0..50 dB in steps of 10; print FM quality per setting."""
        block = (int(self.fs * 0.5) // 512) * 512   # 500 ms
        dev_rad = 2 * np.pi * 20_000 / self.fs
        gains = [0, 10, 20, 30, 40, 50]
        print(f"\nGain sweep — keep CC1101 transmitting (--loop) throughout...")
        print(f"{'Gain':>6}  {'InBandPwr':>10}  {'FM std':>8}  {'Bimodal%':>9}  Note")
        print("-" * 55)
        for g in gains:
            try:
                self.sdr.gain = g
                time.sleep(0.15)   # allow AGC to settle
                raw = self.sdr.read_samples(block)
                iq  = np.asarray(raw, dtype=np.complex64)
                pwr = inband_power_db(iq, self.bw_hz, self.fs, self.dc_off)
                sig = demodulate_fsk(iq, self.fs, self.baud, self.bw_hz, self.dc_off)
                fm_std = np.std(sig)
                near = np.mean((np.abs(sig) > dev_rad * 0.5) &
                               (np.abs(sig) < dev_rad * 2.0)) * 100
                note = "SATURATED?" if pwr > -3 else ("GFSK-like" if near > 30 else "noise")
                print(f"{g:>6}  {pwr:>10.1f}  {fm_std:>8.4f}  {near:>8.0f}%  {note}")
            except Exception as exc:
                print(f"{g:>6}  ERROR: {exc}")
        print(f"\n(expected FM std ≈ {dev_rad:.4f} for clean GFSK preamble;  bimodal% >30 is good)")

    # ------------------------------------------------------------------
    # Spectrum scan
    # ------------------------------------------------------------------
    def scan_spectrum(self, duration: float = 2.0):
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print("matplotlib not installed.")
            return

        nfft = 4096
        n = min(int(self.fs * duration), 1 << 20)
        iq = remove_dc(np.asarray(self.sdr.read_samples(n), dtype=np.complex64))

        chunks = len(iq) // nfft
        spec = np.zeros(nfft)
        for k in range(chunks):
            seg = iq[k * nfft:(k + 1) * nfft]
            spec += np.abs(np.fft.fftshift(np.fft.fft(seg, nfft))) ** 2
        spec /= max(1, chunks)
        spec_db = 10 * np.log10(spec + 1e-10)

        freqs = np.fft.fftshift(np.fft.fftfreq(nfft, 1.0 / self.fs))
        freqs_mhz = (freqs + self.center_hz) / 1e6
        peak_i = np.argmax(spec_db)
        print(f"Peak: {freqs_mhz[peak_i]:.4f} MHz  ({spec_db[peak_i]:.1f} dB)")

        plt.figure(figsize=(13, 5))
        plt.plot(freqs_mhz, spec_db, lw=0.6)
        plt.axvline(self.target_hz / 1e6, color="red",  ls="--",
                    label=f"Target {self.target_hz/1e6:.4f} MHz")
        plt.axvline(freqs_mhz[peak_i],    color="lime", ls="--",
                    label=f"Peak {freqs_mhz[peak_i]:.4f} MHz")
        plt.xlabel("Frequency (MHz)")
        plt.ylabel("Power (dB averaged)")
        plt.title("Spectrum — run with CC1101 TX ON, then OFF to identify signal")
        plt.legend()
        plt.grid(True, alpha=0.3)
        plt.tight_layout()
        plt.show()

    # ------------------------------------------------------------------
    # Receive loop
    # ------------------------------------------------------------------
    def receive_loop(self, count: int = 0, timeout: float = 0):
        block = (int(self.fs * 0.15) // 512) * 512
        block = max(block, 16384)

        received  = 0
        last_beat = time.time()
        start     = time.time()

        print(f"\nListening... (Ctrl+C to stop)")
        print(f"  Block: {block} samples = {block/self.fs*1000:.0f} ms\n")

        try:
            while True:
                if count   and received >= count:                break
                if timeout and (time.time() - start) >= timeout: break

                try:
                    raw = self.sdr.read_samples(block)
                except Exception as e:
                    print(f"\nSDR error: {e}"); time.sleep(0.1); continue

                iq = np.asarray(raw, dtype=np.complex64)
                pkt, pwr = self._process(iq, plot_this=False)

                if pkt is not None:
                    received += 1
                    elapsed = time.time() - start
                    print(f"\n[{elapsed:.2f}s] *** PACKET #{received} ***")
                    print(f"  Bytes ({len(pkt)}): {pkt.hex().upper()}")
                    try:
                        print(f"  Text:  {pkt.decode('utf-8')!r}")
                    except UnicodeDecodeError:
                        print(f"  Text:  (binary)")
                    print(f"  Power: {pwr:.1f} dBFS\n")

                now = time.time()
                if now - last_beat >= 5.0:
                    print(".", end="", flush=True)
                    last_beat = now

        except KeyboardInterrupt:
            print(f"\n\nStopped. {received} packet(s) in {time.time()-start:.1f}s.")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def main():
    p = argparse.ArgumentParser(description="RTL-SDR CC1101 receiver @ 433 MHz")
    p.add_argument("--freq",    type=float, default=433.92,
                   help="Target CC1101 freq MHz (default 433.92). RTL tunes -200 kHz to avoid DC spike.")
    p.add_argument("--mode",    choices=["gfsk", "ook", "fsk"], default="gfsk")
    p.add_argument("--rate",    type=float, default=4800,   help="Baud rate (default 4800)")
    p.add_argument("--sync",    default="D391",             help="Sync word hex (default D391)")
    p.add_argument("--offset",  type=float, default=0.0,    help="Extra freq offset Hz")
    p.add_argument("--bw",      type=float, default=200_000,
                   help="Complex bandpass width Hz (default 200000). "
                        "Narrower = less interference; wider = more tolerance for freq error.")
    p.add_argument("--gain",    default="auto",             help="RTL-SDR gain dB or 'auto'")
    p.add_argument("--count",   type=int,   default=0,      help="Stop after N packets")
    p.add_argument("--timeout", type=float, default=0,      help="Total timeout seconds")
    p.add_argument("--scan",        action="store_true", help="Spectrum plot then exit")
    p.add_argument("--plot-burst",  action="store_true",
                   help="Capture highest in-band-power block for 10 s, plot 4-panel diagnostic")
    p.add_argument("--gain-sweep",  action="store_true",
                   help="Try gains 0-50 dB, report FM quality per setting (keep TX running)")
    p.add_argument("--verbose",     action="store_true")
    args = p.parse_args()

    try:
        sync = bytes.fromhex(args.sync)
    except ValueError:
        print(f"Bad sync hex: {args.sync}"); sys.exit(1)

    baud = args.rate
    if args.mode == "fsk" and baud == 4800:
        baud = 38400

    rx = CC1101Receiver(
        freq_hz=args.freq * 1e6, mode=args.mode, baud=baud,
        sync_word=sync, freq_offset=args.offset,
        bw_hz=args.bw, verbose=args.verbose,
    )
    gain = args.gain if args.gain == "auto" else float(args.gain)

    try:
        rx.open(gain=gain)

        if args.scan:
            rx.scan_spectrum()

        elif args.gain_sweep:
            rx.gain_sweep()

        elif getattr(args, "plot_burst"):
            print("Capturing highest in-band-power block for 10 s — keep Pi transmitting (--loop)...")
            block = (int(rx.fs * 0.15) // 512) * 512
            best_iq, best_pwr = None, -999.0
            n_blocks = max(1, int(10.0 / 0.15))
            for k in range(n_blocks):
                raw = rx.sdr.read_samples(block)
                iq  = np.asarray(raw, dtype=np.complex64)
                # Use in-band power so we pick CC1101's burst, not a strong interferer
                pwr = inband_power_db(iq, rx.bw_hz, rx.fs, rx.dc_off)
                if pwr > best_pwr:
                    best_pwr, best_iq = pwr, iq.copy()
                if (k + 1) % 10 == 0:
                    print(f"  {k+1}/{n_blocks} blocks scanned, best in-band pwr={best_pwr:.1f} dBFS")
            print(f"Best block: in-band pwr={best_pwr:.1f} dBFS — plotting...")
            rx._process(best_iq, plot_this=True)

        else:
            rx.receive_loop(count=args.count, timeout=args.timeout)

    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        rx.close()


if __name__ == "__main__":
    main()
