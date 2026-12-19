// Movimiento en lazo cerrado y odometria. H es el hardware real o el simulado.
// Marco global: X hacia adelante al iniciar, Y a la izquierda, yaw + hacia la izquierda.
#pragma once
#include <math.h>
#include <stdint.h>
#include "Config.h"

enum Error : uint8_t { SIN_ERROR, PARADO, FALLO_IMU, MOTOR_SIN_PULSOS, TIEMPO_AGOTADO, GIRO_INVERTIDO, GIRO_NO_COINCIDE };

const float A_RAD = 0.01745329f, A_GRAD = 57.29578f;

inline float limitar(float v, float m) { return v > m ? m : (v < -m ? -m : v); }

template <class H> class Carro {
public:
    float x = 0, y = 0, yaw = 0, dps = 0;
    float dpsMax = 0;                   // mayor velocidad de giro vista (diagnostico)
    float asimetria;                    // PWM que se suma a la derecha y se resta a la izquierda
    float ultimaDistancia = 0;          // segun encoders, para el comando "real"

    Carro(H &hw, Config &cfg) : asimetria(cfg.asimetria), h(hw), c(cfg) {}

    // Mide el sesgo del giroscopio. El carro debe estar quieto.
    bool iniciar() {
        h.motores(0, 0);
        asimetria = c.asimetria;
        h.servo(angulo = c.angArriba);
        return calibrar();
    }
    bool calibrar() {
        imuOk = false;
        for (uint8_t intento = 0; intento < 5 && !imuOk; intento++) {
            float suma = 0, mn = 1e6f, mx = -1e6f, g; bool sat, bien = true;
            for (uint8_t i = 0; i < 200 && bien; i++) {
                uint32_t t = h.us();
                while ((uint32_t)(h.us() - t) < 5000) h.espera();
                bien = h.giro(g, sat);
                suma += g; if (g < mn) mn = g; if (g > mx) mx = g;
            }
            if (bien && mx - mn < 4) { sesgo = suma / 200; imuOk = true; }
            else for (uint32_t t = h.ms(); h.ms() - t < 100;) h.espera();   // darle tiempo a despertar
        }
        fallosImu = 0;
        h.pulsos(antL, antR); tUlt = h.us();
        return imuOk;
    }
    void origen(float px, float py) { x = px; y = py; yaw = rumboPedido = 0; }

    // Llamar seguido cuando el carro esta en reposo.
    void reposo() { if ((uint32_t)(h.us() - tUlt) >= PASO_US) actualizar(); }

    Error avanzar(float mm) {
        if (!preparar()) return error;
        float x0 = x, y0 = y, r = rumboPedido;
        recta(x0, y0, r, mm);
        ultimaDistancia = fabs((x - x0) * cos(r * A_RAD) + (y - y0) * sin(r * A_RAD));
        return error;
    }
    Error girar(float grados) {
        if (preparar()) girarA(rumboPedido += grados);
        return error;
    }

    // Orden suelta de subir o bajar: no necesita la IMU.
    Error moverLapiz(bool bajar) {
        error = SIN_ERROR; activo = false; tUlt = h.us();
        exigeImu = false;
        lapiz(bajar);
        exigeImu = true;
        return error;
    }

    // ---- Primitivas para figuras: devuelven false si hubo error ----
    bool preparar() {
        error = SIN_ERROR; activo = false;
        if (!imuOk && !calibrar()) return falla(FALLO_IMU);
        tUlt = h.us(); h.pulsos(antL, antR);
        // Se encadenan los rumbos pedidos, no los obtenidos, para no sumar errores.
        // Si difieren mucho es que movieron el carro a mano o la orden anterior fallo.
        if (fabs(yaw - rumboPedido) > 12) rumboPedido = yaw;
        return true;
    }
    Error resultado() const { return error; }

    // Sube o baja de a un grado, despacio.
    bool lapiz(bool bajar) {
        const int meta = bajar ? c.angAbajo : c.angArriba;
        if (angulo == meta) return true;
        while (angulo != meta) {
            angulo += angulo < meta ? 1 : -1;
            h.servo(angulo);
            if (!asentar(SERVO_MS_POR_GRADO)) return false;
        }
        return asentar(150);
    }

    // Recta que pasa por (x0,y0) con ese rumbo; mm negativo = marcha atras.
    bool recta(float x0, float y0, float rumbo, float mm) {
        Camino k; k.arco = false; k.x = x0; k.y = y0; k.rumbo = rumbo;
        return seguir(k, mm);
    }

    // Arco a la izquierda. El avance se acumula entre llamadas: meta es el total desde iniciarArco.
    void iniciarArco(float xc, float yc, float radio) {
        arco.arco = true; arco.x = xc; arco.y = yc; arco.radio = radio;
        arco.avance = 0; arco.fi = atan2(y - yc, x - xc);
    }
    bool arcoHasta(float metaMm) { return seguir(arco, metaMm); }

    bool girarA(float objetivo) {
        // Cada intento frena donde predice que va a parar; si queda corto o largo, repite mas lento.
        for (uint8_t i = 0; i < 4 && fabs(objetivo - yaw) > TOL_GIRO; i++)
            if (!pivotar(objetivo, i ? W_MIN : W_MAX)) return false;
        return true;
    }

    // Grados del ultimo giro segun las ruedas, para contrastar con el giroscopio.
    float giroEncoders() const { return (giroL + giroR) / 40 * PERIMETRO_MM / TROCHA_MM * A_GRAD; }

    // Lleva el centro del eje a (px,py), de frente o en reversa, lo que gire menos.
    bool irA(float px, float py) {
        float dx = px - x, dy = py - y, dist = sqrt(dx * dx + dy * dy);
        if (dist < TOL_POS) return true;
        float r = cercano(atan2(dy, dx) * A_GRAD);
        if (fabs(r - yaw) > 90) { r += r > yaw ? -180 : 180; dist = -dist; }
        if (!girarA(r)) return false;
        dx = px - x; dy = py - y;
        return recta(x, y, r, dist);
    }

    // Deja el eje en (px,py) mirando a g. Al pivotar el centro se corre un poco: si fue mucho, repite.
    bool colocar(float px, float py, float g) {
        for (uint8_t i = 0; i < 3; i++) {
            if (!irA(px, py) || !girarA(cercano(g))) return false;
            const float dx = px - x, dy = py - y;
            if (dx * dx + dy * dy < TOL_POS * TOL_POS) break;
        }
        return true;
    }

    // Angulo equivalente a g mas proximo al yaw acumulado.
    float cercano(float g) const { return g + 360 * floor((yaw - g) / 360 + 0.5f); }

    float offset() const { return c.offsetLapiz; }

private:
    struct Camino { bool arco; float x, y, rumbo, radio, avance, fi; };

    static const uint32_t PASO_US = 10000;
    static const uint8_t MAX_FALLOS_IMU = 15;   // 150 ms guiandose solo por las ruedas
    static constexpr float TOL_GIRO = 2, TOL_POS = 12;
    static constexpr float W_MAX = 110, W_MIN = 55;         // grados/s al pivotar
    static constexpr float V_MIN = 90, FRENADO = 350;       // mm/s y mm/s^2 al llegar
    static constexpr float K_RUMBO = 8, K_LATERAL = 0.5f, K_PIVOTE = 6, KD_PIVOTE = 0.12f;
    static constexpr float KP_V = 0.06f, KI_V = 0.5f;       // PWM por mm/s
    static constexpr float KP_W = 0.6f, KI_W = 3;       // PWM por grado/s
    static constexpr float PWM_POR_MMS = 0.15f;

    H &h; Config &c;
    Camino arco;
    Error error = SIN_ERROR;
    float rumboPedido = 0;
    float sesgo = 0, velL = 0, velR = 0, refuerzoL = 0, refuerzoR = 0;
    float giroL = 0, giroR = 0;         // recorrido de cada rueda en el giro actual, en bordes
    // Aprendidos en marcha: PWM que cuesta vencer la friccion y tiempo que tarda en parar.
    float friccion = 78, tFreno = 0.07f, tFrenoGiro = 0.07f;
    uint32_t tUlt = 0, antL = 0, antR = 0;
    uint16_t quietoL = 0, quietoR = 0;  // ms desde el ultimo pulso
    uint16_t quieto = 0;                // ms con todo el carro detenido
    int8_t dirL = 1, dirR = 1;
    uint8_t fallosImu = 0;
    int angulo = 110;
    bool imuOk = false, exigeImu = true, activo = false;

    void actualizar() {
        const uint32_t ahora = h.us();
        const float dt = (uint32_t)(ahora - tUlt) * 1e-6f;
        tUlt = ahora;
        float g = 0; bool sat = false;
        if (!h.giro(g, sat) || sat) { if (++fallosImu >= MAX_FALLOS_IMU) imuOk = false; }
        else { fallosImu = 0; dps = (g - sesgo) * c.escalaGiro; if (fabs(dps) > dpsMax) dpsMax = fabs(dps); }

        uint32_t l, r; h.pulsos(l, r);
        const uint16_t nl = l - antL, nr = r - antR, ms = (uint16_t)(dt * 1000 + 0.5f);
        antL = l; antR = r;
        giroL += nl / c.pprL * 40; giroR += nr / c.pprR * 40;
        quietoL = nl ? 0 : (quietoL < 5000 ? quietoL + ms : quietoL);
        quietoR = nr ? 0 : (quietoR < 5000 ? quietoR + ms : quietoR);

        // Detenido de verdad: corrige la deriva del giroscopio en vez de integrarla.
        // Exige quietud sostenida: al terminar de frenar el carro aun se arrastra un poco.
        if (activo || fallosImu || fabs(dps) > 1.5f || nl || nr) quieto = 0;
        else if (quieto < 5000) quieto += ms;
        if (quieto > 500) { sesgo += 0.005f * (g - sesgo); dps = 0; }
        const float dl = PERIMETRO_MM * dirL * nl / c.pprL, dr = PERIMETRO_MM * dirR * nr / c.pprR;
        const float dS = (dl + dr) / 2;
        const float dYaw = fallosImu ? (dr - dl) / TROCHA_MM * A_GRAD : dps * dt, medio = (yaw + dYaw / 2) * A_RAD;
        x += dS * cos(medio); y += dS * sin(medio); yaw += dYaw;
        h.velocidades(velL, velR);
        velL *= PERIMETRO_MM / c.pprL; velR *= PERIMETRO_MM / c.pprR;
    }

    bool paso() {
        while ((uint32_t)(h.us() - tUlt) < PASO_US) {
            if (h.pararSolicitado()) return falla(PARADO);
            h.espera();
        }
        actualizar();
        return imuOk || !exigeImu ? true : falla(FALLO_IMU);
    }
    bool asentar(uint16_t ms) {
        const uint32_t t = h.ms();
        while (h.ms() - t < ms) if (!paso()) return false;
        return true;
    }
    bool falla(Error e) {
        if (error == SIN_ERROR) error = e;
        h.frenar();
        const uint32_t t = h.ms();
        while (h.ms() - t < 150) { if ((uint32_t)(h.us() - tUlt) >= PASO_US) actualizar(); h.espera(); }
        h.motores(0, 0); activo = false;
        return false;
    }
    void arrancar() { quietoL = quietoR = 0; refuerzoL = refuerzoR = 0; activo = true; }
    bool detener() {
        h.frenar();
        if (!asentar(130)) return false;
        h.motores(0, 0);
        bool bien = asentar(70);
        activo = false;
        return bien;
    }
    bool atascado() const { return quietoL > 900 || quietoR > 900; }

    // Si una rueda deja de dar pulsos, sube su PWM hasta que arranca y quita el refuerzo al instante.
    static int potencia(float u, uint16_t quieto, float &refuerzo, int8_t &dir) {
        if (quieto > 60) refuerzo += 2.5f; else refuerzo = 0;
        if (refuerzo > PWM_MAX) refuerzo = PWM_MAX;
        dir = u > 0 ? 1 : -1;
        return (int)limitar(u + dir * refuerzo, PWM_MAX);
    }
    void aplicar(float l, float r) {
        const int pl = potencia(l, quietoL, refuerzoL, dirL);
        const int pr = potencia(r, quietoR, refuerzoR, dirR);
        h.motores(pl, pr);
    }
    bool empujando() const { return refuerzoL > 0 || refuerzoR > 0; }

    // Un giro sobre el eje a velocidad angular regulada con el giroscopio.
    bool pivotar(float objetivo, float wMax) {
        const float e = objetivo - yaw, s = e > 0 ? 1 : -1, yaw0 = yaw;
        const uint32_t t0 = h.ms(), limite = 3000 + (uint32_t)(fabs(e) * 45);
        float base = friccion + 5, w, resto;
        giroL = giroR = 0;
        arrancar();
        for (;;) {
            if (!paso()) return false;
            w = s * dps; resto = s * (objetivo - yaw);
            if (resto <= w * tFrenoGiro || resto <= 0) break;
            if (s * (yaw - yaw0) < -20) return falla(GIRO_INVERTIDO);
            if (giroEncoders() > 1.5f * fabs(e) + 50) return falla(GIRO_NO_COINCIDE);
            if (atascado()) return falla(MOTOR_SIN_PULSOS);
            if (h.ms() - t0 > limite) return falla(TIEMPO_AGOTADO);
            float wRef = W_MIN + 1.5f * resto;
            if (wRef > wMax) wRef = wMax;
            const float ew = wRef - w;
            if (!empujando()) base = limitar(base + KI_W * ew * 0.01f, 150);
            const float u = base + KP_W * ew;
            // Iguala el recorrido de ambas ruedas para que el centro no se corra.
            const float eq = limitar(asimetria + K_PIVOTE * (giroL - giroR) + KD_PIVOTE * (velL - velR), 45);
            const float l = u - eq, r = u + eq;
            aplicar(-s * (l < 1 ? 1 : l), s * (r < 1 ? 1 : r));
        }
        if (!detener()) return false;
        if (w > 30) aprender(tFrenoGiro, (resto - s * (objetivo - yaw)) / w);
        return true;
    }
    static void aprender(float &t, float medido) { t += 0.4f * (limitar(medido, 0.3f) - t); if (t < 0) t = 0; }

    // Rumbo deseado, desvio a la izquierda del camino y avance a lo largo de el.
    void referencia(Camino &k, float &rumbo, float &lateral, float &avance) {
        const float dx = x - k.x, dy = y - k.y;
        if (!k.arco) {
            const float cs = cos(k.rumbo * A_RAD), sn = sin(k.rumbo * A_RAD);
            rumbo = k.rumbo; lateral = dy * cs - dx * sn; avance = dx * cs + dy * sn;
            return;
        }
        const float fi = atan2(dy, dx);
        float d = fi - k.fi;
        if (d > (float)M_PI) d -= 2 * (float)M_PI;
        if (d < -(float)M_PI) d += 2 * (float)M_PI;
        k.fi = fi; k.avance += d * k.radio;
        rumbo = cercano(fi * A_GRAD + 90);
        lateral = k.radio - sqrt(dx * dx + dy * dy); avance = k.avance;
    }

    // Dos lazos: la velocidad de avance con los encoders y la de giro con el giroscopio.
    bool seguir(Camino &k, float meta) {
        float rumbo, lateral, avance, v, resto;
        referencia(k, rumbo, lateral, avance);
        const float dir = k.arco ? 1 : (meta >= 0 ? 1 : -1);
        const uint32_t t0 = h.ms(), limite = 3000 + (uint32_t)(fabs(meta - avance) * 25);
        float base = friccion, vRef = V_MIN;
        arrancar();
        for (;;) {
            if (!paso()) return false;
            referencia(k, rumbo, lateral, avance);
            v = (velL + velR) / 2; resto = dir * (meta - avance);
            if (resto <= v * tFreno || resto <= 0) break;
            if (atascado()) return falla(MOTOR_SIN_PULSOS);
            if (h.ms() - t0 > limite) return falla(TIEMPO_AGOTADO);
            const float e = rumbo - dir * limitar(K_LATERAL * lateral, 12) - yaw;
            if (fabs(e) > 60) return falla(GIRO_INVERTIDO);

            // Rampa de subida y de bajada: llegar despacio evita torcerse al frenar.
            float tope = sqrt(V_MIN * V_MIN + 2 * FRENADO * resto);
            if (tope > c.velocidad) tope = c.velocidad;
            vRef += FRENADO * 0.01f;
            if (vRef > tope) vRef = tope;

            const float ev = vRef - v;
            const float w = (k.arco ? vRef / k.radio * A_GRAD : 0) + limitar(K_RUMBO * e, 60);
            const float ew = w - dps;
            if (!empujando()) {
                base = limitar(base + KI_V * ev * 0.01f, 150);
                asimetria = limitar(asimetria + dir * KI_W * ew * 0.01f * (k.arco ? 0.3f : 1), 40);
            }
            const float u = base + KP_V * ev + PWM_POR_MMS * vRef;
            const float giro = KP_W * ew + w * A_RAD * TROCHA_MM / 2 * PWM_POR_MMS + dir * asimetria;
            float l = dir * u - giro, r = dir * u + giro;
            // Nunca invertir una rueda mientras se traza: los encoders no miden sentido.
            if (l * dir < 1) l = dir;
            if (r * dir < 1) r = dir;
            aplicar(l, r);
        }
        if (base > 40 && base < 130) friccion += 0.3f * (base - friccion);
        if (!detener()) return false;
        referencia(k, rumbo, lateral, avance);
        if (v > 40) aprender(tFreno, (resto - dir * (meta - avance)) / v);
        return true;
    }
};
