// Caja negra: ultimos movimientos en EEPROM, para leerlos por USB despues ("log").
#pragma once
#include <stdint.h>

struct Registro {
    uint16_t numero; char texto[8]; uint8_t error, reinicios;
    int16_t x, y, yaw, giroEnc, dps;     // dps: maximo visto
    uint16_t bordesL, bordesR, crudosL, fallosI2C, ms;
};
