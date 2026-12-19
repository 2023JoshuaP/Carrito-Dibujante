// Parametros calibrables. "guardar" los conserva en EEPROM.
#pragma once
#include <stdint.h>
#include <string.h>

const int PWM_MAX = 170;
const float PERIMETRO_MM = 204.2035f;   // rueda de 65 mm
const float TROCHA_MM = 130.0f;
const uint8_t SERVO_MS_POR_GRADO = 30;  // mas alto = mas lento (multiplos de 10)

struct Config {
    float pprL = 40, pprR = 40;         // conteos filtrados por vuelta
    float escalaGiro = 1;               // angulo real / medido; negativo si el eje Z esta invertido
    float offsetLapiz = -40;            // mm del eje de ruedas al plumon; + = adelante, - = atras
    float escalaFigura = 1;
    int16_t velocidad = 170;            // mm/s en recta
    int16_t asimetria = 7;              // PWM de mas que necesita el motor derecho
    int16_t angArriba = 110, angAbajo = 100;     // segun como quedo pegado el servo
};

struct ConfigGuardada { Config config; uint16_t suma; };

inline uint16_t sumaConfig(const Config &c) {
    const uint8_t *p = (const uint8_t *)&c;
    uint16_t a = 0xCA43;                // cambia si cambia el formato
    for (uint8_t i = 0; i < sizeof c; i++) a = (uint16_t)((a << 5 | a >> 11) ^ p[i]);
    return a;
}
inline ConfigGuardada empaquetar(const Config &c) { ConfigGuardada g; g.config = c; g.suma = sumaConfig(c); return g; }
inline bool desempaquetar(const ConfigGuardada &g, Config &c) {
    if (g.suma != sumaConfig(g.config)) return false;
    c = g.config; return true;
}
