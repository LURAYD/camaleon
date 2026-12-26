// Un microcontrolador de verdad para la prueba: un ESP32 que contesta la tabla del watchdog de TI.
//
//   Basys 3, Pmod JA          ESP32 (los dos a 3,3 V)
//   JA1  pregunta   ------->  GPIO16
//   JA2  respuesta  <--330--  GPIO17      y una resistencia de 4,7 k entre JA2 y 3,3 V
//   JA4  permiso    ------->  GPIO4       1 = puede contestar
//   GND             --------  GND
//   En un ESP32-WROVER los pines 16 y 17 los usa su memoria: cambia ENTRA y SALE.
#include "hal/gpio_ll.h"

const int ENTRA = 16, SALE = 17, PERMISO = 4;
const long BAUDIOS = 57600;

const uint32_t FILA[16] = {0xFF0FF000, 0xB040BF4F, 0xE919E616, 0xA656A959, 0x75857A8A, 0x3ACA35C5, 0x63936C9C, 0x2CDC23D3,
                           0xD222DD2D, 0x9D6D9262, 0xC434CB3B, 0x8B7B8474, 0x58A857A7, 0x17E718E8, 0x4EBE41B1, 0x01F10EFE};

void setup() {
  pinMode(PERMISO, INPUT_PULLDOWN);
  Serial2.begin(BAUDIOS, SERIAL_8N1, ENTRA, SALE);
  Serial2.setRxFIFOFull(1);          // avisa con cada byte, sin esperar mas
  gpio_ll_od_enable(&GPIO, SALE);    // solo baja el cable; asi no choca con Camaleon
}

void loop() {
  if (Serial2.available()) {
    uint8_t q = Serial2.read();
    if (digitalRead(PERMISO)) Serial2.write((uint8_t)(FILA[q & 15] >> (8 * (q >> 4 & 3))));
  }
}
