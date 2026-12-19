// Figuras del enunciado, en mm. x = derecha, y = adelante. Escala 100 %.
// El plumon arranca sobre el primer vertice y el carro mira hacia +y.
#pragma once
#include <stdint.h>
#include "Carro.h"

#ifdef __AVR__
#include <avr/pgmspace.h>
#else
#define PROGMEM
#define pgm_read_word(p) (*(p))
#endif

struct Vertice { float x, y; };

const float RADIO_CIRCULO_MM = 200;
const uint8_t TRAZOS_CIRCULO = 5;
const float TRAZO_GRADOS = 48, PERIODO_GRADOS = 72;

static const int16_t FLECHA[][2] PROGMEM = {
    {-70, 0}, {-70, 190}, {-148, 190}, {0, 390}, {148, 190}, {70, 190}, {70, 0}};

static const int16_t PINO[][2] PROGMEM = {
    {-45, 0}, {-45, 80}, {-210, 80}, {-75, 195}, {-188, 215}, {-83, 295}, {-155, 328},
    {0, 460},
    {155, 328}, {83, 295}, {188, 215}, {75, 195}, {210, 80}, {45, 80}, {45, 0}};

inline uint8_t numVertices(uint8_t figura) {
    return figura == 2 ? sizeof FLECHA / sizeof FLECHA[0] : sizeof PINO / sizeof PINO[0];
}
inline Vertice vertice(uint8_t figura, uint8_t i) {
    const int16_t *p = figura == 2 ? FLECHA[i] : PINO[i];
    Vertice v = {(float)(int16_t)pgm_read_word(p), (float)(int16_t)pgm_read_word(p + 1)};
    return v;
}

template <class C> bool dibujarCirculo(C &k, float escala) {
    // Si el plumon no esta sobre el eje, el eje recorre un radio algo menor.
    const float rp = RADIO_CIRCULO_MM * escala, d = k.offset(), r = sqrt(rp * rp - d * d);
    k.iniciarArco(-d, r, r);
    for (uint8_t i = 0; i < TRAZOS_CIRCULO; i++) {
        const float g = i * PERIODO_GRADOS;
        if (!k.lapiz(false) || !k.arcoHasta(g * A_RAD * r)) return false;
        if (!k.lapiz(true) || !k.arcoHasta((g + TRAZO_GRADOS) * A_RAD * r)) return false;
    }
    return k.lapiz(false);
}

template <class C> bool dibujarPolilinea(C &k, uint8_t figura, float escala) {
    const Vertice o = vertice(figura, 0);
    const float d = k.offset();
    float px = 0, py = 0;               // plumon en el marco global
    for (uint8_t i = 1; i < numVertices(figura); i++) {
        const Vertice v = vertice(figura, i);
        const float qx = (v.y - o.y) * escala, qy = -(v.x - o.x) * escala;
        const float rumbo = atan2(qy - py, qx - px), cs = cos(rumbo), sn = sin(rumbo);
        const float x0 = px - d * cs, y0 = py - d * sn;   // donde debe estar el eje
        // Pivotar con el plumon apoyado mancha la esquina y hace patinar las ruedas.
        if (!k.lapiz(false) || !k.colocar(x0, y0, rumbo * A_GRAD) || !k.lapiz(true)) return false;
        const float g = k.cercano(rumbo * A_GRAD);
        const float largo = sqrt((qx - px) * (qx - px) + (qy - py) * (qy - py));
        if (!k.recta(x0, y0, g, largo)) return false;
        px = qx; py = qy;
    }
    return k.lapiz(false);
}

template <class C> Error dibujar(C &k, uint8_t figura, float escala) {
    if (!k.preparar()) return k.resultado();
    k.origen(-k.offset(), 0);
    if (figura == 1) dibujarCirculo(k, escala); else dibujarPolilinea(k, figura, escala);
    return k.resultado();
}

// Secuencia pedida por el profesor, tal como estaba en carro_completo.ino.
template <class C> Error rutaProfesor(C &k) {
    if (!k.preparar() || !k.lapiz(false)) return k.resultado();
    if (k.avanzar(1000) || k.girar(-90)) return k.resultado();
    if (!k.lapiz(true)) return k.resultado();
    if (k.avanzar(1000) || k.girar(270)) return k.resultado();
    if (!k.lapiz(false)) return k.resultado();
    if (k.avanzar(1000) || k.girar(-90)) return k.resultado();
    if (!k.lapiz(true)) return k.resultado();
    return k.avanzar(1000);
}
