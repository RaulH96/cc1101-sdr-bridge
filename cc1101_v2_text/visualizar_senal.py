

import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from rtlsdr import RtlSdr

from receptor import (
    DemodularGfsk, RecuperarReloj,
    BytesABits, BitsABytes, CalcularCrc,
    FrecuenciaObjetivoHz, VelocidadBaudios, AnchoBandaHz,
    DesplazamientoSpikeHz, GananciaDb, PalabraSincronizacion,
    UmbralSilencioDbfs,
)

TASA_MUESTREO  = 1_000_000
ARCHIVO_SALIDA = os.path.join(os.path.dirname(__file__), "diagnostico_senal.png")


# =============================================================================
# Igual que DecodificarPaquete pero devuelve también las posiciones
# de cada sección dentro de la lista de Bits para poder dibujarlas.
# =============================================================================
def _BuscarPosiciones(Bits: list, Sincronizacion: bytes):
    SincNormal    = BytesABits(Sincronizacion)
    SincInvertido = [1 - b for b in SincNormal]
    LongitudSinc  = len(SincNormal)
    PreAmbuloAA   = BytesABits(bytes([0xAA, 0xAA]))
    PreAmbulo55   = BytesABits(bytes([0x55, 0x55]))

    for i in range(16, len(Bits) - LongitudSinc - 8):
        VentanaSinc    = Bits[i:i + LongitudSinc]
        ErrorNormal    = sum(a != b for a, b in zip(VentanaSinc, SincNormal))
        ErrorInvertido = sum(a != b for a, b in zip(VentanaSinc, SincInvertido))
        if min(ErrorNormal, ErrorInvertido) > 1:
            continue

        Preambulo = Bits[i - 16:i]
        ErrorAA   = sum(a != b for a, b in zip(Preambulo, PreAmbuloAA))
        Error55   = sum(a != b for a, b in zip(Preambulo, PreAmbulo55))
        if min(ErrorAA, Error55) > 7:
            continue

        BitsDatos = Bits[i + LongitudSinc:]
        if ErrorInvertido < ErrorNormal:
            BitsDatos = [1 - b for b in BitsDatos]

        BytesDatos = BitsABytes(BitsDatos)
        if not BytesDatos:
            continue

        Longitud = BytesDatos[0]
        if Longitud == 0 or Longitud > 63:
            continue
        if len(BytesDatos) < 1 + Longitud + 2:
            continue

        Datos       = BytesDatos[1:1 + Longitud]
        CrcRecibido = (BytesDatos[1 + Longitud] << 8) | BytesDatos[2 + Longitud]
        if CalcularCrc(bytes([Longitud]) + Datos) != CrcRecibido:
            continue

        # Posiciones en índice de bit
        PreambIni = i - 16
        SyncIni   = i
        SyncFin   = i + LongitudSinc
        LongIni   = SyncFin
        LongFin   = LongIni + 8
        DatIni    = LongFin
        DatFin    = DatIni + Longitud * 8
        CrcIni    = DatFin
        CrcFin    = CrcIni + 16

        return Datos, {
            "preambulo": (PreambIni, SyncIni),
            "sync":      (SyncIni,   SyncFin),
            "longitud":  (LongIni,   LongFin),
            "datos":     (DatIni,    DatFin),
            "crc":       (CrcIni,    CrcFin),
        }

    return None, None


# =============================================================================
# Genera y guarda la imagen de diagnóstico
# =============================================================================
def GenerarImagenDiagnostico(IQ: np.ndarray, SeñalFM: np.ndarray,
                              Bits: list, Posiciones: dict, Texto: str):
    FONDO       = "#1a1a2e"
    FONDO_EJE   = "#16213e"
    COLOR_TEXTO = "#e0e0e0"
    COLORES = {
        "preambulo": "#ff8a65",
        "sync":      "#ce93d8",
        "longitud":  "#80cbc4",
        "datos":     "#fff176",
        "crc":       "#ef9a9a",
    }
    ETIQUETAS = {
        "preambulo": "Preámbulo\n0xAAAA",
        "sync":      "Sync\n0xD391",
        "longitud":  f"Longitud\n{len(Texto)} bytes",
        "datos":     f'Datos\n"{Texto}"',
        "crc":       "CRC\n16 bits",
    }

    Fig, Ejes = plt.subplots(3, 1, figsize=(16, 9), facecolor=FONDO)

    for Eje in Ejes:
        Eje.set_facecolor(FONDO_EJE)
        Eje.tick_params(colors=COLOR_TEXTO)
        for Borde in Eje.spines.values():
            Borde.set_edgecolor("#444466")

    # Posiciones clave en ms compartidas por los 3 paneles
    MuestrasPorBit = TASA_MUESTREO / VelocidadBaudios
    PreambIni_ms   = Posiciones["preambulo"][0] * MuestrasPorBit / TASA_MUESTREO * 1000
    SyncFin_ms     = Posiciones["sync"][1]      * MuestrasPorBit / TASA_MUESTREO * 1000
    DatFin_ms      = Posiciones["crc"][1]       * MuestrasPorBit / TASA_MUESTREO * 1000

    # Panel 1 — Magnitud IQ
    TiempoIQ = np.arange(len(IQ)) / TASA_MUESTREO * 1000   # ms
    Ejes[0].plot(TiempoIQ, np.abs(IQ), color="#4fc3f7", linewidth=0.4)
    Ejes[0].axvline(PreambIni_ms, color=COLORES["preambulo"], linewidth=1.0, linestyle="--", alpha=0.8)
    Ejes[0].axvline(SyncFin_ms,   color=COLORES["sync"],      linewidth=1.0, linestyle="--", alpha=0.8)
    Ejes[0].axvline(DatFin_ms,    color=COLORES["crc"],       linewidth=1.0, linestyle="--", alpha=0.8)
    Ejes[0].set_ylabel("Magnitud IQ", color=COLOR_TEXTO)
    Ejes[0].set_title("Señal IQ cruda (magnitud)", color=COLOR_TEXTO, pad=4)
    Ejes[0].set_xlim(TiempoIQ[0], TiempoIQ[-1])
    Ejes[0].set_xlabel("Tiempo (ms)", color=COLOR_TEXTO)

    # Panel 2 — Señal FM demodulada
    TiempoFM = np.arange(len(SeñalFM)) / TASA_MUESTREO * 1000
    Ejes[1].plot(TiempoFM, SeñalFM, color="#a5d6a7", linewidth=0.4)
    Ejes[1].axhline(0, color="#666688", linewidth=0.8, linestyle="--")
    Ejes[1].axvline(PreambIni_ms, color=COLORES["preambulo"], linewidth=1.0, linestyle="--", alpha=0.8)
    Ejes[1].axvline(SyncFin_ms,   color=COLORES["sync"],      linewidth=1.0, linestyle="--", alpha=0.8)
    Ejes[1].axvline(DatFin_ms,    color=COLORES["crc"],       linewidth=1.0, linestyle="--", alpha=0.8)
    Ejes[1].set_ylabel("Amplitud FM", color=COLOR_TEXTO)
    Ejes[1].set_title("Señal FM demodulada  (+  = bit 1  /  −  = bit 0)",
                       color=COLOR_TEXTO, pad=4)
    Ejes[1].set_xlim(TiempoFM[0], TiempoFM[-1])
    Ejes[1].set_xlabel("Tiempo (ms)", color=COLOR_TEXTO)

    # Panel 3 — Bits con secciones etiquetadas (eje x en ms para alinear con paneles 1 y 2)
    TiempoBits = np.arange(len(Bits)) * MuestrasPorBit / TASA_MUESTREO * 1000

    Ejes[2].step(TiempoBits, Bits, color="#90caf9", linewidth=0.8, where="post")
    Ejes[2].set_xlim(TiempoIQ[0], TiempoIQ[-1])   # mismo rango que IQ y FM
    Ejes[2].set_ylim(-0.5, 2.3)
    Ejes[2].set_yticks([0, 1])
    Ejes[2].set_yticklabels(["0", "1"], color=COLOR_TEXTO)
    Ejes[2].set_ylabel("Bit", color=COLOR_TEXTO)
    Ejes[2].set_xlabel("Tiempo (ms)", color=COLOR_TEXTO)
    Ejes[2].set_title("Bits decodificados", color=COLOR_TEXTO, pad=4)

    # Alturas escalonadas para evitar solapamiento en secciones angostas
    AlturaEtiqueta = {
        "preambulo": 1.55,
        "sync":      1.90,
        "longitud":  1.55,
        "datos":     1.90,
        "crc":       1.55,
    }

    for Seccion, (Ini, Fin) in Posiciones.items():
        Ini_ms    = Ini * MuestrasPorBit / TASA_MUESTREO * 1000
        Fin_ms    = Fin * MuestrasPorBit / TASA_MUESTREO * 1000
        Centro_ms = (Ini_ms + Fin_ms) / 2
        Altura    = AlturaEtiqueta[Seccion]
        Ejes[2].axvspan(Ini_ms, Fin_ms, alpha=0.25, color=COLORES[Seccion])
        Ejes[2].annotate("", xy=(Centro_ms, 1.10), xytext=(Centro_ms, Altura - 0.05),
                         arrowprops=dict(arrowstyle="-", color=COLORES[Seccion],
                                         alpha=0.5, lw=0.8))
        Ejes[2].text(Centro_ms, Altura, ETIQUETAS[Seccion],
                     ha="center", va="bottom", fontsize=7.5,
                     color=COLORES[Seccion], fontweight="bold",
                     linespacing=1.3)

    Parches = [mpatches.Patch(color=c, label=s, alpha=0.7)
               for s, c in COLORES.items()]
    Ejes[2].legend(handles=Parches, loc="lower right",
                   facecolor=FONDO, labelcolor=COLOR_TEXTO, fontsize=7)

    plt.suptitle(f'CC1101 GFSK — "{Texto}"',
                 color=COLOR_TEXTO, fontsize=13, fontweight="bold")
    plt.tight_layout()
    Fig.savefig(ARCHIVO_SALIDA, dpi=150, bbox_inches="tight", facecolor=FONDO)
    plt.close(Fig)
    print(f"Imagen guardada: {ARCHIVO_SALIDA}")


# =============================================================================
# Main — captura datos reales y genera la imagen al primer paquete válido
# =============================================================================
def main():
    MuestrasPorBit   = TASA_MUESTREO / VelocidadBaudios
    FrecuenciaDongle = FrecuenciaObjetivoHz - DesplazamientoSpikeHz
    TamanoBloque     = (int(TASA_MUESTREO * 0.15) // 512) * 512

    Dongle = RtlSdr()
    Dongle.sample_rate = TASA_MUESTREO
    Dongle.center_freq = FrecuenciaDongle
    Dongle.gain        = GananciaDb

    print(f"Escuchando en {FrecuenciaDongle/1e6:.4f} MHz ...")
    print("Transmite desde la Pi y se generará la imagen automáticamente.")
    print("Ctrl+C para cancelar.\n")

    try:
        while True:
            MuestrasRaw = Dongle.read_samples(TamanoBloque)
            IQ          = np.asarray(MuestrasRaw, dtype=np.complex64)
            Potencia    = 10 * np.log10(np.mean(np.abs(IQ) ** 2) + 1e-10)

            if Potencia < UmbralSilencioDbfs:
                continue

            SeñalFM       = DemodularGfsk(IQ, TASA_MUESTREO, VelocidadBaudios,
                                          AnchoBandaHz, DesplazamientoSpikeHz)
            TodasLasFases = RecuperarReloj(SeñalFM, MuestrasPorBit)

            for Bits in TodasLasFases:
                Datos, Posiciones = _BuscarPosiciones(Bits, PalabraSincronizacion)
                if Datos is not None:
                    try:
                        Texto = Datos.decode("utf-8")
                    except UnicodeDecodeError:
                        Texto = Datos.hex()
                    print(f"Paquete: {Texto!r}  ({Potencia:.1f} dBFS)")
                    GenerarImagenDiagnostico(IQ, SeñalFM, Bits, Posiciones, Texto)
                    return

    except KeyboardInterrupt:
        print("Cancelado.")
    finally:
        Dongle.close()


if __name__ == "__main__":
    main()
