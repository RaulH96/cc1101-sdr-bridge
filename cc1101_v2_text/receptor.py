import time
import numpy as np
from rtlsdr import RtlSdr
from scipy import signal as sp_signal

FrecuenciaObjetivoHz  = 433_842_800   
VelocidadBaudios      = 4800          
AnchoBandaHz          = 200_000              # Filtro pasabanda ±100 kHz (rechaza otros 433 MHz)
PalabraSincronizacion = bytes([0xD3, 0x91])   
GananciaDb            = 20            
UmbralSilencioDbfs    = -18.0         

# El RTL-SDR tiene un spike de DC en su frecuencia central.
# Para que no caiga sobre la señal, sintonizamos 200 kHz abajo y luego
# desplazamos la señal por software.
DesplazamientoSpikeHz = 200_000

# 0 — Funciones de apoyo: CRC  (Cyclic Redundancy Check) y conversión de bits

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


# 1 — Demodulación GFSK
def DemodularGfsk(IQ: np.ndarray, TasaMuestreo: float,
                  Baudios: float, AnchoBanda: float,
                  DesplazamientoHz: float) -> np.ndarray:

    # 1a. Eliminar offset de DC (error del hardware del dongle)
    IQ = IQ - np.mean(IQ)

    # 1b. Mover la señal desde +200 kHz al centro (0 Hz)
    t = np.arange(len(IQ), dtype=np.float32)
    IQ = IQ * np.exp(-2j * np.pi * DesplazamientoHz * t / TasaMuestreo).astype(np.complex64)

    # 1c. Filtro pasabanda ±100 kHz butter(6, corte)
    Nyquist = TasaMuestreo / 2.0
    b, a = sp_signal.butter(6, (AnchoBanda / 2) / Nyquist, btype="low")
    IQ = (sp_signal.filtfilt(b, a, IQ.real) +
          1j * sp_signal.filtfilt(b, a, IQ.imag)).astype(np.complex64)

    # 1d. Discriminador FM: calcular la frecuencia instantánea
    #     Si la frecuencia subió  → valor positivo  → bit = 1
    #     Si la frecuencia bajó   → valor negativo  → bit = 0
    IQ = IQ / (np.abs(IQ) + 1e-12)
    SeñalFM = np.angle(IQ[1:] * np.conj(IQ[:-1]))

    # 1e. Filtro paso bajo al doble de la velocidad de bit (suaviza ruido)
    b2, a2 = sp_signal.butter(5, (Baudios * 1.1) / Nyquist, btype="low")
    SeñalFM = sp_signal.filtfilt(b2, a2, SeñalFM)

    # 1f. Eliminar offset de frecuencia residual (si el CC1101 no está exacto en frecuencia)
    SeñalFM = sp_signal.filtfilt([1.0, -1.0], [1.0, -0.9999], SeñalFM)

    return SeñalFM



# 2 — Recuperación de reloj (16 fases)
# El CC1101 transmite a 4800 bits/seg. Tenemos 208 muestras por bit.
# Probamos 16 puntos de muestreo distintos; uno de ellos esta cerca del centro.

def RecuperarReloj(SeñalFM: np.ndarray, MuestrasPorBit: float) -> list:
    """Devuelve 16 listas de bits, una por cada fase de muestreo."""
    NumFases = 16
    TodasLasFases = []
    for Fase in range(NumFases):
        Desplazamiento = Fase * MuestrasPorBit / NumFases
        Bits = []
        i = Desplazamiento
        while i < len(SeñalFM):
            Bits.append(1 if SeñalFM[int(i)] >= 0 else 0)
            i += MuestrasPorBit
        TodasLasFases.append(Bits)
    return TodasLasFases



# 3 — Decodificación del paquete
# Busca en la lista de bits:
#   [preámbulo 0xAAAA] [sync 0xD391] [longitud] [datos] [CRC]
# Verifica el CRC para confirmar que el paquete es real y no ruido.

def DecodificarPaquete(Bits: list, Sincronizacion: bytes) -> bytes | None:

    SincNormal   = BytesABits(Sincronizacion)
    SincInvertido = [1 - b for b in SincNormal]
    LongitudSinc = len(SincNormal)
    PreAmbuloAA  = BytesABits(bytes([0xAA, 0xAA]))
    PreAmbulo55  = BytesABits(bytes([0x55, 0x55]))

    for i in range(16, len(Bits) - LongitudSinc - 8):

        # Verificar que los bits en la posición i coincidan con el sync word
        VentanaSinc   = Bits[i:i + LongitudSinc]
        ErrorNormal   = sum(a != b for a, b in zip(VentanaSinc, SincNormal))
        ErrorInvertido = sum(a != b for a, b in zip(VentanaSinc, SincInvertido))
        ErrorSinc     = min(ErrorNormal, ErrorInvertido)
        if ErrorSinc > 1:
            continue  # No es el sync word, seguir buscando

        # Verificar que los 16 bits antes del sync sean preámbulo 0xAAAA
        Preambulo    = Bits[i - 16:i]
        ErrorAA      = sum(a != b for a, b in zip(Preambulo, PreAmbuloAA))
        Error55      = sum(a != b for a, b in zip(Preambulo, PreAmbulo55))
        ErrorPreambulo = min(ErrorAA, Error55)
        if ErrorPreambulo > 7:
            continue  # No tiene preámbulo válido

        # Extraer los bits de datos después del sync word
        BitsDatos = Bits[i + LongitudSinc:]
        if ErrorInvertido < ErrorNormal:
            BitsDatos = [1 - b for b in BitsDatos]  # corregir polaridad invertida

        BytesDatos = BitsABytes(BitsDatos)
        if not BytesDatos:
            continue

        # Leer el byte de longitud (primer byte después del sync)
        Longitud = BytesDatos[0]
        if Longitud == 0 or Longitud > 63:
            continue  # Longitud inválida

        # Verificar que haya suficientes bytes (datos + 2 bytes de CRC)
        if len(BytesDatos) < 1 + Longitud + 2:
            continue

        # Extraer datos y verificar CRC
        Datos       = BytesDatos[1:1 + Longitud]
        CrcRecibido = (BytesDatos[1 + Longitud] << 8) | BytesDatos[2 + Longitud]
        CrcEsperado = CalcularCrc(bytes([Longitud]) + Datos)

        if CrcRecibido != CrcEsperado:
            continue  # CRC no coincide: ruido o bit errors

        return Datos  # Paquete válido

    return None


def main():
    TasaMuestreoHz    = 1_000_000
    MuestrasPorBit    = TasaMuestreoHz / VelocidadBaudios
    FrecuenciaDongle  = FrecuenciaObjetivoHz - DesplazamientoSpikeHz

    # Tamaño del bloque: 150 ms de audio
    TamanoBloque = (int(TasaMuestreoHz * 0.15) // 512) * 512

    # buffer: guarda el final del bloque anterior para no perder
    # paquetes que caigan en la frontera entre dos bloques
    MaxBits      = (4 + 2 + 1 + 63 + 2) * 8
    TamanoOverlap = int(MaxBits * TasaMuestreoHz / VelocidadBaudios * 1.3)
    BufferOverlap = np.array([], dtype=np.complex64)

    Dongle = RtlSdr()
    Dongle.sample_rate = TasaMuestreoHz
    Dongle.center_freq = FrecuenciaDongle
    Dongle.gain        = GananciaDb

    print("=" * 50)
    print("  RECEPTOR CC1101 — RTL-SDR")
    print("=" * 50)
    print(f"  Frecuencia objetivo : {FrecuenciaObjetivoHz/1e6:.4f} MHz")
    print(f"  Dongle sintonizado  : {FrecuenciaDongle/1e6:.4f} MHz")
    print(f"  Tasa de muestreo    : {TasaMuestreoHz/1e6:.1f} MSps")
    print(f"  Velocidad           : {VelocidadBaudios} baudios")
    print(f"  Sync word           : {PalabraSincronizacion.hex().upper()}")
    print(f"  Ganancia            : {GananciaDb} dB")
    print(f"\n  Escuchando... Ctrl+C para parar\n")

    from visualizar_senal import GenerarImagenDiagnostico, _BuscarPosiciones

    ContadorPaquetes = 0
    TiempoInicio     = time.time()

    try:
        while True:

            # --- Paso 1: Capturar bloque de muestras IQ del dongle ---
            MuestrasRaw = Dongle.read_samples(TamanoBloque)
            IQNuevo     = np.asarray(MuestrasRaw, dtype=np.complex64)

            # --- Paso 2: Power gate — saltar bloques de silencio ---
            PotenciaDb = 10 * np.log10(np.mean(np.abs(IQNuevo) ** 2) + 1e-10)

            # Pegar overlap del bloque anterior al inicio del bloque actual
            if len(BufferOverlap):
                IQCombinado = np.concatenate([BufferOverlap, IQNuevo])
            else:
                IQCombinado = IQNuevo

            # Guardar el final de este bloque para el siguiente
            BufferOverlap = (IQNuevo[-TamanoOverlap:]
                             if len(IQNuevo) > TamanoOverlap
                             else IQNuevo.copy())

            if PotenciaDb < UmbralSilencioDbfs:
                continue  # Silencio, no hay transmisión

            # --- Paso 3: Demodular GFSK ---
            SeñalFM = DemodularGfsk(
                IQCombinado, TasaMuestreoHz,
                VelocidadBaudios, AnchoBandaHz,
                DesplazamientoSpikeHz
            )

            # --- Paso 4: Recuperar el reloj de bits (16 fases) ---
            TodasLasFases = RecuperarReloj(SeñalFM, MuestrasPorBit)

            # --- Paso 5: Intentar decodificar en cada fase hasta que el CRC pase ---
            PaqueteRecibido = None
            BitsValidos     = None
            for Bits in TodasLasFases:
                PaqueteRecibido = DecodificarPaquete(Bits, PalabraSincronizacion)
                if PaqueteRecibido is not None:
                    BitsValidos = Bits
                    break

            # --- Paso 6: Mostrar el mensaje recibido ---
            if PaqueteRecibido is not None:
                ContadorPaquetes += 1
                Tiempo = time.time() - TiempoInicio
                print(f"[{Tiempo:.2f}s] PAQUETE #{ContadorPaquetes}")
                print(f"  Bytes   : {PaqueteRecibido.hex().upper()}")
                try:
                    print(f"  Texto   : {PaqueteRecibido.decode('utf-8')!r}")
                except UnicodeDecodeError:
                    print(f"  Texto   : (binario)")
                print(f"  Potencia: {PotenciaDb:.1f} dBFS\n")
                _, Posiciones = _BuscarPosiciones(BitsValidos, PalabraSincronizacion)
                if Posiciones:
                    Texto = PaqueteRecibido.decode("utf-8", errors="replace")
                    GenerarImagenDiagnostico(IQCombinado, SeñalFM, BitsValidos, Posiciones, Texto)

    except KeyboardInterrupt:
        print(f"\nDetenido. {ContadorPaquetes} paquete(s) recibido(s) "
              f"en {time.time()-TiempoInicio:.1f}s.")
    finally:
        Dongle.close()


if __name__ == "__main__":
    main()
