// Lee el nivel del LM393 una vez por milisegundo y solo acepta un cambio cuando se sostiene.
// La salida de estos modulos oscila decenas de veces al cruzar cada borde (medido: ~80),
// asi que contar flancos por interrupcion no sirve.
// Disco de 20 ranuras -> 40 cambios por vuelta.
#pragma once
#include <stdint.h>

struct FiltroEncoder {
    // A la velocidad maxima esperada hay ~11 ms entre bordes reales.
    static const uint8_t MUESTRAS = 5;
    volatile uint32_t cuenta = 0;
    volatile uint32_t crudos = 0;     // cambios sin filtrar: si supera mucho a cuenta, hay ruido
    uint8_t acumulado = 0;
    bool nivel = false, anterior = false;
    // Muestras transcurridas en los dos ultimos intervalos y desde el ultimo borde. Se usan dos
    // porque ranura y diente no miden lo mismo.
    uint8_t intervalo[2] = {255, 255}, desde = 255;

    void iniciar(bool n) { nivel = anterior = n; acumulado = n ? MUESTRAS : 0; }
    inline void muestrear(bool n) {
        if (n != anterior) { anterior = n; crudos = crudos + 1; }
        if (n) { if (acumulado < MUESTRAS) acumulado++; } else if (acumulado) acumulado--;
        if (acumulado == (nivel ? 0 : MUESTRAS)) {
            nivel = !nivel; cuenta = cuenta + 1;
            intervalo[0] = intervalo[1]; intervalo[1] = desde; desde = 0;
        } else if (desde < 255) desde++;
    }
    // Bordes por segundo; cae sola a 0 si la rueda se detiene. Muestras de 1.024 ms.
    float velocidad() const {
        if (desde == 255 || intervalo[1] == 255) return 0;
        const uint16_t par = (uint16_t)intervalo[0] + intervalo[1];
        const uint16_t medio = intervalo[0] == 255 ? intervalo[1] : par / 2;
        const uint16_t t = desde > medio ? desde : medio;
        return t ? 976.5625f / t : 0;
    }
};
