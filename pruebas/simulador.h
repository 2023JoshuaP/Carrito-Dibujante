// Carrito simulado: motores desiguales, zona muerta, inercia, encoders cuantizados,
// giroscopio con ruido y sesgo residual. Implementa la misma interfaz que HardwareUno.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>
#include "FiltroEncoder.h"

struct Punto { double x, y; };

struct Simulador {
    // Parametros fisicos (se varian en las pruebas)
    // Ajustados al registro del carro real (2026-12-15): w300 en ~1 s (350-400 mm/s a PWM 125/140),
    // izq90 y der90 con 79 y 61 bordes en total en vez de 40, y el circulo aborta.
    double gananciaL = 7.2, gananciaR = 6.4;      // mm/s por unidad PWM sobre la zona muerta
    double arranqueL = 100, arranqueR = 112;      // PWM minimo para vencer friccion estatica
    double cinetica = 74;                         // PWM que consume la friccion en movimiento
    double rugosidad = 10;                        // variacion lenta de la friccion, en PWM
    double ruedaLoca = 14;                        // PWM de mas en una rueda mientras la loca se orienta
    double tau = 0.12, tauFrenoL = 0.07, tauFrenoR = 0.12;
    double trocha = 130, mmPorPulso = 204.2035 / 40;
    double ruidoGiro = 0.15, sesgoGiro = 0.05, signoGiro = 1;
    double offsetLapiz = 0;
    bool motorLMuerto = false, imuRoto = false;
    bool imuSeReinicia = false;                   // se duerme 80 ms cada 400 ms con motores activos
    uint32_t imuDespiertaMs = 0;                  // amanece dormida hasta este momento
    uint32_t pararEnMs = 0xFFFFFFFF;

    // Estado
    double x = 0, y = 0, yaw = 0, vL = 0, vR = 0, rotL = 1.7, rotR = 3.1;
    uint32_t bordesL = 0, bordesR = 0;
    FiltroEncoder encL, encR; double tMuestra = 0;
    uint64_t t = 1000;
    int uL = 0, uR = 0, pwmMaxVisto = 0;
    bool freno = false;
    int angServo = 110;                           // calibrado en el carro: 100 = apoyado, 110 = levantado
    int saltoServo = 0;                           // mayor cambio ordenado de una vez
    bool lapizAbajo() const { return angServo < 105; }
    double giroMax = 0;
    std::mt19937 gen{7};
    std::vector<std::vector<Punto>> trazos;
    bool lapizAntes = false;

    uint32_t us() { return (uint32_t)t; }
    uint32_t ms() { return (uint32_t)(t / 1000); }
    bool giro(float &dps, bool &saturado) {
        if (imuRoto || ms() < imuDespiertaMs) return false;
        if (imuSeReinicia && (uL || uR) && ms() % 400 < 80) return false;
        std::normal_distribution<double> n(0, ruidoGiro);
        double w = (vR - vL) / trocha * 180 / M_PI;
        giroMax = std::max(giroMax, std::fabs(w));
        dps = (float)(signoGiro * w + sesgoGiro + n(gen));
        saturado = false;
        return true;
    }
    void pulsos(uint32_t &l, uint32_t &r) {
        l = encL.cuenta; r = encR.cuenta;
    }
    void velocidades(float &l, float &r) { l = encL.velocidad(); r = encR.velocidad(); }
    void motores(int l, int r) {
        uL = l; uR = r; freno = false;
        pwmMaxVisto = std::max({pwmMaxVisto, std::abs(l), std::abs(r)});
    }
    void frenar() { uL = uR = 0; freno = true; }
    void servo(int g) { saltoServo = std::max(saltoServo, std::abs(g - angServo)); angServo = g; }
    bool pararSolicitado() { return ms() >= pararEnMs; }

    double ruL = 0, ruR = 0, loca = 0, angLoca = 0;
    double objetivo(int u, double v, double arranque, double ganancia, double extra) {
        double a = std::abs(u);
        if (std::fabs(v) < 5 && a < arranque + extra) return 0;
        if (a <= cinetica + extra) return 0;
        return (u > 0 ? 1 : -1) * (a - cinetica - extra) * ganancia;
    }
    // Las ranuras estan fijas en el disco: al invertir se vuelve a cruzar el mismo borde.
    void girarRueda(double &rot, double d, uint32_t &bordes) {
        long antes = (long)std::floor(rot / mmPorPulso); rot += d;
        bordes += (uint32_t)std::labs((long)std::floor(rot / mmPorPulso) - antes);
    }
    void espera() {
        const double dt = 0.0005;
        t += 500;
        std::normal_distribution<double> n(0, 1);
        const double q = std::sqrt(2 * dt / 0.25);          // friccion con memoria de ~0.25 s
        ruL += -ruL * dt / 0.25 + rugosidad * q * n(gen);
        ruR += -ruR * dt / 0.25 + rugosidad * q * n(gen);
        // La rueda loca se alinea con la velocidad de su punto de apoyo (90 mm detras del eje).
        double vc = (vL + vR) / 2, wc = (vR - vL) / trocha;
        if (std::hypot(vc, 90 * wc) > 10) {
            double deseado = std::atan2(-90 * wc, vc), e = std::remainder(deseado - angLoca, 2 * M_PI);
            angLoca += e * std::hypot(vc, 90 * wc) * dt / 25;
            loca = ruedaLoca * std::sin(e);
        }
        double oL = motorLMuerto ? 0 : objetivo(uL, vL, arranqueL, gananciaL, ruL + std::max(0.0, loca));
        double oR = objetivo(uR, vR, arranqueR, gananciaR, ruR + std::max(0.0, -loca));
        vL += (oL - vL) * dt / (freno ? tauFrenoL : tau); vR += (oR - vR) * dt / (freno ? tauFrenoR : tau);
        girarRueda(rotL, vL * dt, bordesL); girarRueda(rotR, vR * dt, bordesR);
        if ((tMuestra += 0.5) >= 1.024) {
            tMuestra -= 1.024;
            encL.muestrear((long)std::floor(rotL / mmPorPulso) & 1); encR.muestrear((long)std::floor(rotR / mmPorPulso) & 1);
        }
        double v = (vL + vR) / 2, w = (vR - vL) / trocha;
        yaw += w * dt; x += v * std::cos(yaw) * dt; y += v * std::sin(yaw) * dt;
        bool abajo = lapizAbajo();
        if (abajo) {
            if (!lapizAntes) trazos.push_back({});
            trazos.back().push_back({x + offsetLapiz * std::cos(yaw), y + offsetLapiz * std::sin(yaw)});
        }
        lapizAntes = abajo;
    }
};
