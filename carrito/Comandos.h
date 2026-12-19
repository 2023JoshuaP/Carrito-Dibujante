// Interprete de comandos de texto. Sin dependencias de Arduino: se prueba en la PC.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

enum Accion : uint8_t {
    NADA, INVALIDO, AVANZAR, RETROCEDER, IZQUIERDA, DERECHA, SUBIR, BAJAR,
    VELOCIDAD, FIGURA, ESCALA, OFFSET, DIST_REAL, GIRO_REAL,
    ANG_ARRIBA, ANG_ABAJO, VER, TELEMETRIA, CERO, RECALIBRAR, GUARDAR, RUTA, REGISTRO, AYUDA, PARAR
};

struct Comando { Accion accion; float valor; };

// min == max significa "no lleva numero".
struct DefComando { char nombre[8]; Accion accion; float minimo, maximo; };

static const DefComando COMANDOS[] = {
    {"w", AVANZAR, 1, 5000},      {"s", RETROCEDER, 1, 5000},
    {"izq", IZQUIERDA, 1, 720},   {"der", DERECHA, 1, 720},
    {"u", SUBIR, 0, 0},           {"j", BAJAR, 0, 0},
    {"v", VELOCIDAD, 100, 350},
    {"e", ESCALA, 40, 300},       {"of", OFFSET, -150, 150},
    {"real", DIST_REAL, 50, 6000}, {"g", GIRO_REAL, -1080, 1080},
    {"ar", ANG_ARRIBA, 1, 179},   {"ab", ANG_ABAJO, 1, 179},
    {"t", VER, 0, 0},             {"tel", TELEMETRIA, 0, 0},
    {"z", CERO, 0, 0},            {"cal", RECALIBRAR, 0, 0},
    {"guardar", GUARDAR, 0, 0},   {"x", RUTA, 0, 0},
    {"log", REGISTRO, 0, 0},
    {"h", AYUDA, 0, 0},           {"!", PARAR, 0, 0},
    {"", FIGURA, 1, 3},           // "1", "2" o "3" a secas
};

inline Comando interpretar(const char *s) {
    const Comando malo = {INVALIDO, 0};
    char nombre[8]; uint8_t n = 0;
    while (*s == ' ') s++;
    for (; *s && strchr("0123456789.- \r\t", *s) == 0; s++) {
        if (n == sizeof nombre - 1) return malo;
        nombre[n++] = (*s >= 'A' && *s <= 'Z') ? *s + 32 : *s;
    }
    nombre[n] = 0;
    while (*s == ' ') s++;

    bool negativo = (*s == '-'), punto = false;
    if (negativo) s++;
    float v = 0, peso = 0.1f; uint8_t digitos = 0;
    for (; (*s >= '0' && *s <= '9') || *s == '.'; s++) {
        if (*s == '.') { if (punto) return malo; punto = true; continue; }
        digitos++;
        if (punto) { v += (*s - '0') * peso; peso /= 10; } else v = v * 10 + (*s - '0');
    }
    if ((negativo || punto) && !digitos) return malo;
    while (*s == ' ' || *s == '\r' || *s == '\t') s++;
    if (*s) return malo;
    if (!n && !digitos) return {NADA, 0};
    if (negativo) v = -v;

    for (const DefComando &d : COMANDOS) {
        if (strcmp(nombre, d.nombre)) continue;
        bool lleva = d.minimo != d.maximo;
        if (lleva != (digitos > 0)) return malo;
        if (lleva && (v < d.minimo || v > d.maximo)) return malo;
        if (d.accion == FIGURA && v != floor(v)) return malo;
        return {d.accion, v};
    }
    return malo;
}
