"""
  python3 transmisor_img.py                  
  python3 transmisor_img.py foto.png        
"""

import sys
import os
import time
import numpy as np
from PIL import Image
from cc1101 import CC1101

_DirectorioScript = os.path.dirname(os.path.abspath(__file__))

def _RutaImagen(nombre: str) -> str:
    if os.path.isabs(nombre):
        return nombre
    if os.path.exists(nombre):
        return nombre
    return os.path.join(_DirectorioScript, nombre)

ArchivoImagen = _RutaImagen(sys.argv[1] if len(sys.argv) > 1 else "imagen.jpg")
BytesPorPaquete = 60             
DelaySegundos   = 0.15           
IndicePotencia  = 5              # Potencia Tx (0=mínima, 7=máxima)
PinGdo0         = 25
PinGdo2         = 24


# Preparar la imagen
def PrepararImagen(RutaArchivo: str) -> bytes:
    if not os.path.exists(RutaArchivo):
        print(f"ERROR: no se encontró el archivo '{RutaArchivo}'")
        sys.exit(1)
    Img = Image.open(RutaArchivo).convert('L').resize((64, 64), Image.LANCZOS)
    print(f"Imagen '{RutaArchivo}' cargada → convertida a 64×64 escala de grises")
    return np.array(Img, dtype=np.uint8).flatten().tobytes()


# Dividir en paquetes
# Cada paquete lleva una cabecera de 2 bytes: [índice, total]
# seguida de hasta 60 bytes de datos de imagen.
# Con 4096 bytes ÷ 60 = 69 paquetes en total.

def ArmarPaquetes(DatosImagen: bytes) -> list:
    Bloques = [DatosImagen[i:i + BytesPorPaquete]
               for i in range(0, len(DatosImagen), BytesPorPaquete)]
    Total = len(Bloques)
    Paquetes = []
    for Indice, Bloque in enumerate(Bloques):
        Paquetes.append(bytes([Indice, Total]) + Bloque)
    return Paquetes


def main():
    # Cargar y dividir la imagen
    DatosImagen = PrepararImagen(ArchivoImagen)
    Paquetes    = ArmarPaquetes(DatosImagen)
    Total       = len(Paquetes)

    print(f"Tamaño total   : {len(DatosImagen)} bytes")
    print(f"Paquetes       : {Total} × {BytesPorPaquete} bytes + 2 bytes de cabecera")
    print(f"Tiempo estimado: {Total * DelaySegundos:.1f}s por vuelta\n")

    Radio = CC1101(gdo0_pin=PinGdo0, gdo2_pin=PinGdo2)
    Radio.open()

    Info = Radio.get_chip_info()
    print(f"CC1101 detectado: partnum=0x{Info['partnum']:02X}  version=0x{Info['version']:02X}")

    Radio.configure_433mhz_gfsk_4800()
    Radio.set_output_power(IndicePotencia)
    print(f"Modo: GFSK @ 433.92 MHz, 4800 baudios, potencia índice {IndicePotencia}")
    print(f"\nTransmitiendo en bucle... Ctrl+C para parar\n")

    Vuelta = 0
    try:
        while True:
            Vuelta += 1
            print(f"--- Vuelta #{Vuelta} ---")
            for Paquete in Paquetes:
                Indice = Paquete[0]
                Ok     = Radio.transmit(Paquete)
                Estado = "OK" if Ok else "FALLO"
                print(f"  PKT {Indice + 1:3d}/{Total}: {Estado}", flush=True)
                time.sleep(DelaySegundos)

    except KeyboardInterrupt:
        print(f"\nDetenido tras {Vuelta} vuelta(s).")
    finally:
        Radio.idle()
        Radio.close()


if __name__ == "__main__":
    main()
