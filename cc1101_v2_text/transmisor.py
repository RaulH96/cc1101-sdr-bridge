import time
from cc1101 import CC1101

Mensaje          = "Hola desde Pi5 Dr. Alfonso"  # Máx 63 bytes
FrecuenciaMhz    = 433.92                        # MHz — el cristal lo desplaza aprox 76 kHz, frecuencia real 434.224 MHz
IndicePotencia   = 5                             # Potencia: 0 = -30 dBm (mínima) ... 7 = +10 dBm (máxima)
DelaySegundos    = 0.5      
PinGdo0          = 25                       
PinGdo2          = 24      


def main():

    # Inicializar el módulo CC1101 por SPI
    Radio = CC1101(gdo0_pin=PinGdo0, gdo2_pin=PinGdo2)
    Radio.open()

    Info = Radio.get_chip_info()
    print(f"CC1101 detectado: partnum=0x{Info['partnum']:02X}  version=0x{Info['version']:02X}")

    # Configurar modo GFSK a 433 MHz, 4800 baudios
    Radio.configure_433mhz_gfsk_4800()
    Radio.set_output_power(IndicePotencia)

    print(f"Modo     : GFSK @ {FrecuenciaMhz} MHz, 4800 baudios")
    print(f"Potencia : índice {IndicePotencia}")

    # Preparar el payload
    Payload = Mensaje.encode("utf-8")
    if len(Payload) > 63:
        Payload = Payload[:63]
        print("Advertencia: mensaje truncado a 63 bytes")

    print(f"Mensaje  : {Mensaje!r}  ({len(Payload)} bytes)")
    print(f"Hex      : {Payload.hex().upper()}")
    print(f"\nTransmitiendo cada {DelaySegundos}s... Ctrl+C para parar\n")

    # Transmitir en bucle
    Contador = 0
    try:
        while True:
            Ok = Radio.transmit(Payload)
            Contador += 1
            Estado = "OK" if Ok else "FALLO"
            print(f"  TX #{Contador}: {Estado}", flush=True)
            time.sleep(DelaySegundos)

    except KeyboardInterrupt:
        print(f"\nDetenido. {Contador} transmisiones realizadas.")
    finally:
        Radio.idle()
        Radio.close()


if __name__ == "__main__":
    main()
