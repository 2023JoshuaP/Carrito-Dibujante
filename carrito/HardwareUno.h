// Acceso al hardware del carrito. Pines segun contexto_carrito_arduino.md.
#pragma once
#include <Arduino.h>
#include <Servo.h>
#include <SoftwareSerial.h>
#include <Wire.h>
#include "FiltroEncoder.h"
#include "Vertical.h"

const uint8_t ENC_L = 2, ENC_R = 3, PIN_SERVO = 4;
const uint8_t ENA = 6, IN1 = 9, IN2 = 8;     // motor izquierdo
const uint8_t ENB = 5, IN3 = 7, IN4 = 10;    // motor derecho
const int8_t POLARIDAD_L = -1, POLARIDAD_R = 1;
const uint8_t MPU = 0x68;

FiltroEncoder encL, encR;
// Timer0 ya corre a ~1 kHz para millis() y el PWM de D5/D6; aqui solo se aprovecha su
// comparador para muestrear los encoders, sin cambiar su configuracion.
ISR(TIMER0_COMPA_vect) {
    const uint8_t d = PIND;
    encL.muestrear(d & _BV(ENC_L));      // D2 y D3 son PD2 y PD3
    encR.muestrear(d & _BV(ENC_R));
}

class HardwareUno {
public:
    SoftwareSerial bt;
    uint8_t identidad = 0;
    Vertical vertical;
    uint16_t fallosI2C = 0;              // lecturas sin respuesta: cable o contacto flojo
    uint8_t reiniciosImu = 0;            // veces que la IMU se apago sola: alimentacion debil
    HardwareUno() : bt(11, 12) {}

    void apagarMotores() {               // lo primero que corre al encender
        const uint8_t p[] = {ENA, ENB, IN1, IN2, IN3, IN4};
        for (uint8_t i = 0; i < sizeof p; i++) { digitalWrite(p[i], LOW); pinMode(p[i], OUTPUT); }
    }
    void iniciar() {
        Serial.begin(115200);
        bt.begin(9600);
        pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP);
        encL.iniciar(digitalRead(ENC_L)); encR.iniciar(digitalRead(ENC_R));
        TIMSK0 |= _BV(OCIE0A);
        iniciarImu();
    }
    void iniciarImu() {
        Wire.begin();
        Wire.setClock(100000);
        Wire.setWireTimeout(5000, true);
        delay(100);
        despertarImu();
        delay(50);
        uint8_t id;
        identidad = leer(0x75, &id, 1) ? id : 0;
        escribir(0x1C, 0x00);            // acelerometro a +-2 g
        delay(20);
        medirVertical();
    }
    void despertarImu() {
        escribir(0x6B, 0x00);            // despertar
        escribir(0x1A, 0x04);            // pasa bajos
        // +-1000 grados/s: con 130 mm de trocha el carro girando sobre su eje supera
        // los 250 grados/s de la prueba original y el angulo saldria recortado.
        escribir(0x1B, 0x10);
    }
    bool medirVertical() {
        float a[3] = {0, 0, 0}, v[3];
        for (uint8_t i = 0; i < 32; i++) {
            if (!leerEjes(0x3B, v)) return false;
            for (uint8_t k = 0; k < 3; k++) a[k] += v[k] / 32;
            delay(3);
        }
        return vertical.medir(a[0], a[1], a[2]);
    }

    uint32_t ms() { return millis(); }
    uint32_t us() { return micros(); }
    void espera() {}

    // Velocidad de giro alrededor de la vertical real, no del eje Z del modulo.
    bool giro(float &dps, bool &saturado) {
        float g[3];
        if (!leerEjes(0x43, g)) { if (fallosI2C < 65535) fallosI2C++; dormida = true; return false; }
        // Tras una bajada de tension la IMU queda dormida y responde ceros sin dar error.
        // Despierta no da tres ceros exactos: el sesgo de este modulo ronda (139, 31, 9).
        if (g[0] == 0 && g[1] == 0 && g[2] == 0) {
            if (reiniciosImu < 255 && !dormida) reiniciosImu++;
            if (!dormida || (uint32_t)(millis() - tDespertar) > 60) { despertarImu(); tDespertar = millis(); }
            dormida = true;
            return false;
        }
        if (dormida) {                   // las primeras lecturas al despertar no son fiables
            if ((uint32_t)(millis() - tDespertar) < 40) return false;
            dormida = false;
        }
        saturado = false;
        for (uint8_t i = 0; i < 3; i++) if (fabs(g[i]) > 32700) saturado = true;
        dps = vertical.giro(g[0], g[1], g[2]) / 32.8f;
        return true;
    }
    void pulsos(uint32_t &l, uint32_t &r) {
        noInterrupts(); l = encL.cuenta; r = encR.cuenta; interrupts();
    }
    void velocidades(float &l, float &r) {       // bordes/s, sin signo
        noInterrupts(); const FiltroEncoder a = encL, b = encR; interrupts();
        l = a.velocidad(); r = b.velocidad();
    }
    void crudos(uint32_t &l, uint32_t &r) {
        noInterrupts(); l = encL.crudos; r = encR.crudos; interrupts();
    }
    void motores(int l, int r) {
        motor(ENA, IN1, IN2, l * POLARIDAD_L);
        motor(ENB, IN3, IN4, r * POLARIDAD_R);
    }
    void frenar() {                      // entradas iguales con EN alto: freno del L298N
        digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
        digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
        digitalWrite(ENA, HIGH); digitalWrite(ENB, HIGH);
    }
    void servo(int grados) {
        brazo.write(grados);             // antes de attach, para no saltar a 90
        if (!brazo.attached()) brazo.attach(PIN_SERVO);
    }
    // Durante un movimiento solo se atiende '!'; el resto se descarta.
    bool pararSolicitado() {
        bool p = false;
        while (Serial.available()) p |= Serial.read() == '!';
        while (bt.available()) p |= bt.read() == '!';
        return p;
    }

private:
    Servo brazo;
    bool dormida = false;
    uint32_t tDespertar = 0;

    static void motor(uint8_t en, uint8_t a, uint8_t b, int u) {
        digitalWrite(a, u > 0); digitalWrite(b, u < 0);
        analogWrite(en, abs(u));
    }
    static bool escribir(uint8_t reg, uint8_t v) {
        Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(v);
        return Wire.endTransmission() == 0;
    }
public:
    static bool leerEjes(uint8_t reg, float *v) {
        uint8_t b[6];
        if (!leer(reg, b, 6)) return false;
        for (uint8_t i = 0; i < 3; i++) v[i] = (int16_t)((uint16_t)b[2 * i] << 8 | b[2 * i + 1]);
        return true;
    }
    static bool leer(uint8_t reg, uint8_t *b, uint8_t n) {
        Wire.beginTransmission(MPU); Wire.write(reg);
        if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, n) != n) return false;
        while (n--) *b++ = Wire.read();
        return true;
    }
};
