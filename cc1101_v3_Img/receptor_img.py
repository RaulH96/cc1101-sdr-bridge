import time
import numpy as np
import matplotlib
matplotlib.use('TkAgg')          
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from rtlsdr import RtlSdr
from scipy import signal as sp_signal


FrecuenciaObjetivoHz  = 433_842_800        # Frecuencia real del CC1101 (medida con --scan)
VelocidadBaudios      = 4800
AnchoBandaHz          = 200_000
PalabraSincronizacion = bytes([0xD3, 0x91])
GananciaDb            = 20
UmbralSilencioDbfs    = -18.0
DesplazamientoSpikeHz = 200_000
ArchivoSalida         = "imagen_recibida.png"
BytesPorPaquete       = 60                 # Debe coincidir con el transmisor

# Estado global de la imagen reconstruida
Buffer            = np.full(64 * 64, 128, dtype=np.uint8)  # 128 = gris = no recibido
PaquetesRecibidos = set()
TotalPaquetes     = None


def CalcularCrc(Datos: bytes) -> int:
    Crc = 0xFFFF
    for Byte in Datos:
        for _ in range(8):
            if (Crc ^ (Byte << 8)) & 0x8000:
                Crc = ((Crc << 1) ^ 0x8005) & 0xFFFF
            else:
                Crc = (Crc << 1) & 0xFFFF
            Byte = (Byte << 1) & 0xFF
    return Crc


def BytesABits(Datos: bytes) -> list:
    Bits = []
    for Byte in Datos:
        for i in range(7, -1, -1):
            Bits.append((Byte >> i) & 1)
    return Bits


def BitsABytes(Bits: list) -> bytes:
    Salida = []
    for i in range(0, len(Bits) - 7, 8):
        Byte = 0
        for j in range(8):
            Byte = (Byte << 1) | Bits[i + j]
        Salida.append(Byte)
    return bytes(Salida)


def DemodularGfsk(IQ, TasaMuestreo, Baudios, AnchoBanda, DesplazamientoHz):
    IQ = IQ - np.mean(IQ)
    t  = np.arange(len(IQ), dtype=np.float32)
    IQ = IQ * np.exp(-2j * np.pi * DesplazamientoHz * t / TasaMuestreo).astype(np.complex64)

    Nyquist = TasaMuestreo / 2.0
    b, a    = sp_signal.butter(6, (AnchoBanda / 2) / Nyquist, btype="low")
    IQ      = (sp_signal.filtfilt(b, a, IQ.real) +
               1j * sp_signal.filtfilt(b, a, IQ.imag)).astype(np.complex64)

    IQ      = IQ / (np.abs(IQ) + 1e-12)
    SeñalFM = np.angle(IQ[1:] * np.conj(IQ[:-1]))

    b2, a2  = sp_signal.butter(5, (Baudios * 1.1) / Nyquist, btype="low")
    SeñalFM = sp_signal.filtfilt(b2, a2, SeñalFM)
    SeñalFM = sp_signal.filtfilt([1.0, -1.0], [1.0, -0.9999], SeñalFM)
    return SeñalFM


def RecuperarReloj(SeñalFM, MuestrasPorBit):
    TodasLasFases = []
    for Fase in range(16):
        Desplazamiento = Fase * MuestrasPorBit / 16
        Bits = []
        i    = Desplazamiento
        while i < len(SeñalFM):
            Bits.append(1 if SeñalFM[int(i)] >= 0 else 0)
            i += MuestrasPorBit
        TodasLasFases.append(Bits)
    return TodasLasFases


def DecodificarPaquete(Bits, Sincronizacion):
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
        CrcEsperado = CalcularCrc(bytes([Longitud]) + Datos)
        if CrcRecibido != CrcEsperado:
            continue

        return Datos

    return None


#  Plot en tiempo real

def IniciarPlot():
    plt.ion()
    fig = plt.figure(figsize=(6, 7.5))
    fig.patch.set_facecolor('#1e1e1e')

    gs     = gridspec.GridSpec(2, 1, height_ratios=[9, 1], hspace=0.15)
    ax_img = fig.add_subplot(gs[0])
    ax_bar = fig.add_subplot(gs[1])

    im_handle = ax_img.imshow(
        Buffer.reshape(64, 64),
        cmap='gray', vmin=0, vmax=255, interpolation='nearest'
    )
    ax_img.set_title("Esperando paquetes...", fontsize=12, color='white', pad=8)
    ax_img.axis('off')
    ax_img.set_facecolor('#1e1e1e')

    ax_bar.set_xlim(0, 100)
    ax_bar.set_ylim(0, 1)
    ax_bar.set_xticks(range(0, 101, 10))
    ax_bar.set_xticklabels([f"{x}%" for x in range(0, 101, 10)], color='white', fontsize=8)
    ax_bar.set_yticks([])
    ax_bar.set_facecolor('#2d2d2d')
    ax_bar.tick_params(colors='white')
    for spine in ax_bar.spines.values():
        spine.set_edgecolor('#555555')

    barra = ax_bar.barh(0.5, 0, height=0.5, color='steelblue')[0]

    plt.show(block=False)
    fig.canvas.flush_events()
    return im_handle, barra, ax_img, fig


def ActualizarPlot(im_handle, barra, ax_img, fig, n_recibidos, total):
    im_handle.set_data(Buffer.reshape(64, 64))
    Porcentaje = n_recibidos / total * 100 if total else 0
    ax_img.set_title(
        f"Recibidos: {n_recibidos}/{total}  ({Porcentaje:.0f}%)",
        fontsize=12, color='white', pad=8
    )
    barra.set_width(Porcentaje)
    fig.canvas.draw_idle()
    fig.canvas.flush_events()


def GuardarPng(fig=None):
    plt.imsave(ArchivoSalida, Buffer.reshape(64, 64), cmap='gray', vmin=0, vmax=255)
    print(f"  Imagen guardada → {ArchivoSalida}")
    if fig is not None:
        fig.canvas.flush_events()



def main():
    global TotalPaquetes

    TasaMuestreoHz   = 1_000_000
    MuestrasPorBit   = TasaMuestreoHz / VelocidadBaudios
    FrecuenciaDongle = FrecuenciaObjetivoHz - DesplazamientoSpikeHz
    TamanoBloque     = (int(TasaMuestreoHz * 0.15) // 512) * 512
    MaxBits          = (4 + 2 + 1 + 63 + 2) * 8
    TamanoOverlap    = int(MaxBits * TasaMuestreoHz / VelocidadBaudios * 1.3)
    BufferOverlap    = np.array([], dtype=np.complex64)

    # Iniciar el plot
    im_handle, barra, ax_img, fig = IniciarPlot()

    # Abrir el dongle RTL-SDR
    Dongle = RtlSdr()
    Dongle.sample_rate = TasaMuestreoHz
    Dongle.center_freq = FrecuenciaDongle
    Dongle.gain        = GananciaDb

    print("=" * 50)
    print("  RECEPTOR DE IMAGEN CC1101 — RTL-SDR")
    print("=" * 50)
    print(f"  Frecuencia objetivo : {FrecuenciaObjetivoHz/1e6:.4f} MHz")
    print(f"  Dongle sintonizado  : {FrecuenciaDongle/1e6:.4f} MHz")
    print(f"  Ganancia            : {GananciaDb} dB")
    print(f"\n  Escuchando... Ctrl+C para parar\n")

    TiempoInicio = time.time()
    ImagenCompleta = False

    try:
        while True:

            # Paso A: capturar bloque de muestras del dongle
            MuestrasRaw = Dongle.read_samples(TamanoBloque)
            IQNuevo     = np.asarray(MuestrasRaw, dtype=np.complex64)

            PotenciaDb = 10 * np.log10(np.mean(np.abs(IQNuevo) ** 2) + 1e-10)

            if len(BufferOverlap):
                IQCombinado = np.concatenate([BufferOverlap, IQNuevo])
            else:
                IQCombinado = IQNuevo

            BufferOverlap = (IQNuevo[-TamanoOverlap:]
                             if len(IQNuevo) > TamanoOverlap
                             else IQNuevo.copy())

            if PotenciaDb < UmbralSilencioDbfs:
                continue

            # Paso B: demodular y decodificar
            SeñalFM       = DemodularGfsk(IQCombinado, TasaMuestreoHz,
                                          VelocidadBaudios, AnchoBandaHz,
                                          DesplazamientoSpikeHz)
            TodasLasFases = RecuperarReloj(SeñalFM, MuestrasPorBit)

            PaqueteRecibido = None
            for Bits in TodasLasFases:
                PaqueteRecibido = DecodificarPaquete(Bits, PalabraSincronizacion)
                if PaqueteRecibido is not None:
                    break

            # Paso C: procesar el paquete de imagen
            if PaqueteRecibido is None or len(PaqueteRecibido) < 3:
                continue

            Indice = PaqueteRecibido[0]
            Total  = PaqueteRecibido[1]
            Datos  = PaqueteRecibido[2:]

            if Total == 0 or Indice >= Total:
                continue

            TotalPaquetes = Total

            # Escribir los bytes en la posición correcta del buffer
            Inicio = Indice * BytesPorPaquete
            Fin    = min(Inicio + len(Datos), len(Buffer))
            if Inicio >= len(Buffer):
                continue

            Buffer[Inicio:Fin] = np.frombuffer(Datos[:Fin - Inicio], dtype=np.uint8)
            PaquetesRecibidos.add(Indice)

            Tiempo = time.time() - TiempoInicio
            print(f"[{Tiempo:6.1f}s] PKT {Indice + 1:3d}/{Total}"
                  f"  ({len(PaquetesRecibidos)}/{Total} únicos"
                  f"  {len(PaquetesRecibidos)/Total*100:.0f}%)", flush=True)

            # Paso D: actualizar el plot
            ActualizarPlot(im_handle, barra, ax_img, fig,
                           len(PaquetesRecibidos), Total)

            # Paso E: guardar PNG cuando la imagen esté completa
            if not ImagenCompleta and len(PaquetesRecibidos) == Total:
                ImagenCompleta = True
                print(f"\n¡Imagen completa! {Total} paquetes recibidos.")
                GuardarPng(fig)
                ax_img.set_title("¡Imagen completa!", fontsize=12,
                                 color='lightgreen', pad=8)
                fig.canvas.draw_idle()
                fig.canvas.flush_events()

    except KeyboardInterrupt:
        print(f"\nDetenido. {len(PaquetesRecibidos)} paquetes únicos recibidos.")
        if PaquetesRecibidos:
            GuardarPng(fig)
    finally:
        Dongle.close()
        plt.ioff()
        plt.show(block=True)


if __name__ == "__main__":
    main()
