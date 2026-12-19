// Carrito dibujante: figuras 1 (circulo a trazos), 2 (flecha) y 3 (pino) en lazo cerrado.
// USB a 115200 baudios, Bluetooth a 9600. Escribe "h" para ver los comandos.
#include <EEPROM.h>
#include "Comandos.h"
#include "Config.h"
#include "HardwareUno.h"
#include "Carro.h"
#include "Figuras.h"
#include "Registro.h"

HardwareUno hw;
Config cfg;
Carro<HardwareUno> carro(hw, cfg);
bool telemetria = false;
uint32_t tTelemetria = 0;

// Escribe a la vez por USB y Bluetooth. Solo se usa con el carro detenido, porque
// SoftwareSerial bloquea las interrupciones mientras transmite.
struct Doble : Print {
    size_t write(uint8_t b) override { Serial.write(b); hw.bt.write(b); return 1; }
} sal;

struct Entrada { char texto[16]; uint8_t n; bool larga; } porUsb, porBt;

void ayuda() {
    sal.println(F("1 2 3: dibujar circulo, flecha, pino\n"
                  "w100 s100: avanzar, retroceder mm\n"
                  "izq90 der90: girar grados\n"
                  "u j: subir, bajar plumon\n"
                  "!: PARAR   x: ruta del profesor\n"
                  "t: estado  tel: telemetria USB\n"
                  "Ajustes: v170 mm/s, e100 escala %,\n"
                  "of30 mm eje->plumon, ar60 ab120 servo\n"
                  "real980: mm reales del ultimo w/s\n"
                  "z: poner a cero, g360: grados girados a mano\n"
                  "cal: recalibrar gyro, guardar: EEPROM"));
}

void estado() {
    uint32_t l, r, cl, cr;
    hw.pulsos(l, r); hw.crudos(cl, cr);
    sal.print(F("IMU 0x")); sal.print(hw.identidad, HEX);
    sal.print(F(" inclinada ")); sal.print(hw.vertical.inclinacion(), 0);
    sal.print(F(" yaw ")); sal.print(carro.yaw, 1);
    sal.print(F(" ruedas ")); sal.print(carro.giroEncoders(), 0);
    sal.print(F(" x ")); sal.print(carro.x, 0); sal.print(F(" y ")); sal.println(carro.y, 0);
    if (hw.reiniciosImu || hw.fallosI2C) {
        sal.print(F("OJO IMU: apagones ")); sal.print(hw.reiniciosImu);
        sal.print(F(" sin respuesta ")); sal.println(hw.fallosI2C);
    }
    sal.print(F("bordes ")); sal.print(l); sal.print(' '); sal.print(r);
    sal.print(F(" crudos ")); sal.print(cl); sal.print(' '); sal.println(cr);
    sal.print(F("v ")); sal.print(cfg.velocidad); sal.print(F(" asim ")); sal.print(cfg.asimetria);
    sal.print(F(" ppr ")); sal.print(cfg.pprL, 2); sal.print(' '); sal.print(cfg.pprR, 2);
    sal.print(F(" gyro x")); sal.println(cfg.escalaGiro, 4);
    sal.print(F("escala ")); sal.print(cfg.escalaFigura * 100, 0);
    sal.print(F("% offset ")); sal.print(cfg.offsetLapiz, 0);
    sal.print(F(" servo ")); sal.print(cfg.angArriba); sal.print(' '); sal.println(cfg.angAbajo);
}

const int DIR_LOG = 64;
const uint8_t N_LOG = 24;
uint16_t numeroLog = 0;                  // proximo numero; 0xFFFF marca vacio

void leerRegistro(uint8_t i, Registro &r) { EEPROM.get(DIR_LOG + i * (int)sizeof(Registro), r); }

void iniciarLog() {
    Registro r;
    for (uint8_t i = 0; i < N_LOG; i++) {
        leerRegistro(i, r);
        if (r.numero != 0xFFFF && r.numero % N_LOG == i && r.numero >= numeroLog) numeroLog = r.numero + 1;
    }
}
void mostrarLog() {
    Registro r;
    Serial.println(F("n cmd error reiniciosIMU x y yaw giroEnc dpsMax bL bR crudos fallosI2C ms"));
    for (uint8_t k = 0; k < N_LOG; k++) {
        leerRegistro((numeroLog + k) % N_LOG, r);
        if (r.numero >= numeroLog || numeroLog - r.numero > N_LOG) continue;
        r.texto[7] = 0;
        Serial.print(r.numero); Serial.print(' '); Serial.print(r.texto); Serial.print(' '); Serial.print(r.error); Serial.print(' '); Serial.print(r.reinicios);
        const int16_t v[] = {r.x, r.y, r.yaw, r.giroEnc, r.dps};
        for (uint8_t j = 0; j < 5; j++) { Serial.print(' '); Serial.print(v[j]); }
        const uint16_t w[] = {r.bordesL, r.bordesR, r.crudosL, r.fallosI2C, r.ms};
        for (uint8_t j = 0; j < 5; j++) { Serial.print(' '); Serial.print(w[j]); }
        Serial.println();
    }
}

void informar(Error e) {
    switch (e) {
        case SIN_ERROR: sal.println(F("OK")); break;
        case PARADO: sal.println(F("PARADO")); break;
        case FALLO_IMU: sal.println(F("ERROR: IMU sin respuesta o movida al calibrar. Revisa cables y envia cal")); break;
        case MOTOR_SIN_PULSOS: sal.println(F("ERROR: una rueda no da pulsos. Revisa bateria, motor y encoder")); break;
        case TIEMPO_AGOTADO: sal.println(F("ERROR: tiempo agotado")); break;
        case GIRO_NO_COINCIDE: sal.println(F("ERROR: las ruedas patinan o el gyro mide de menos. Si fue dibujando, el plumon aprieta mucho: baja el valor de ab")); break;
        case GIRO_INVERTIDO: sal.println(F("ERROR: rumbo perdido. Ruedas patinando o gyro invertido")); break;
    }
}

bool calibrar() {
    sal.println(F("Calibrando gyro, no mover..."));
    bool bien = carro.calibrar();
    if (bien) sal.println(F("IMU lista")); else informar(FALLO_IMU);
    return bien;
}

void accionar(const Comando &c);

void ejecutar(const char *texto) {
    const Comando c = interpretar(texto);
    const bool mueve = (c.accion >= AVANZAR && c.accion <= DERECHA) || c.accion == FIGURA || c.accion == RUTA;
    if (!mueve) { accionar(c); return; }
    Registro r;
    uint32_t l, d, cl, cd;
    hw.pulsos(l, d); hw.crudos(cl, cd);
    const uint32_t t = millis();
    const float yaw0 = carro.yaw;
    carro.dpsMax = 0;
    accionar(c);
    r.ms = millis() - t;
    r.numero = numeroLog;
    strncpy(r.texto, texto, sizeof r.texto);
    r.error = carro.resultado();
    r.x = carro.x; r.y = carro.y;
    // Las figuras y la ruta reinician o acumulan el yaw: ahi interesa el valor final.
    r.yaw = c.accion <= DERECHA ? carro.yaw - yaw0 : carro.yaw;
    r.reinicios = hw.reiniciosImu;
    r.giroEnc = carro.giroEncoders(); r.dps = carro.dpsMax;
    uint32_t l2, d2, cl2, cd2;
    hw.pulsos(l2, d2); hw.crudos(cl2, cd2);
    r.bordesL = l2 - l; r.bordesR = d2 - d; r.crudosL = cl2 - cl + cd2 - cd; r.fallosI2C = hw.fallosI2C;
    EEPROM.put(DIR_LOG + (numeroLog % N_LOG) * (int)sizeof(Registro), r);
    numeroLog++;
}

void accionar(const Comando &c) {
    const float v = c.valor;
    bool ok = true;                      // ajustes: responder OK al final
    switch (c.accion) {
        case NADA: return;
        case INVALIDO: sal.println(F("Comando invalido. h = ayuda")); return;
        case AVANZAR: informar(carro.avanzar(v)); estado(); return;
        case RETROCEDER: informar(carro.avanzar(-v)); estado(); return;
        case IZQUIERDA: informar(carro.girar(v)); estado(); return;
        case DERECHA: informar(carro.girar(-v)); estado(); return;
        case SUBIR: informar(carro.moverLapiz(false)); return;
        case BAJAR: informar(carro.moverLapiz(true)); return;
        case FIGURA: informar(dibujar(carro, (uint8_t)v, cfg.escalaFigura)); return;
        case RUTA: informar(rutaProfesor(carro)); return;
        case PARAR: hw.motores(0, 0); sal.println(F("PARADO")); return;
        case AYUDA: ayuda(); return;
        case VER: estado(); return;
        case REGISTRO: mostrarLog(); return;
        case TELEMETRIA: telemetria = !telemetria; break;
        case CERO: carro.origen(0, 0); break;
        case RECALIBRAR: hw.iniciarImu(); calibrar(); return;
        case GUARDAR: cfg.asimetria = carro.asimetria; EEPROM.put(0, empaquetar(cfg)); break;
        case VELOCIDAD: cfg.velocidad = v; break;
        case ESCALA: cfg.escalaFigura = v / 100; break;
        case OFFSET: cfg.offsetLapiz = v; break;
        case ANG_ARRIBA: cfg.angArriba = v; break;
        case ANG_ABAJO: cfg.angAbajo = v; break;
        case DIST_REAL: {
            const float k = carro.ultimaDistancia / v;
            ok = k > 0.4f && k < 2.5f;
            if (ok) { cfg.pprL *= k; cfg.pprR *= k; carro.ultimaDistancia = v; }
            break;
        }
        case GIRO_REAL: {
            const float k = fabs(carro.yaw) > 45 ? v / carro.yaw : 0;
            ok = fabs(k) > 0.5f && fabs(k) < 2;
            if (ok) { cfg.escalaGiro *= k; carro.origen(0, 0); }
            break;
        }
    }
    sal.println(ok ? F("OK") : F("Medida incoherente, no aplicada"));
}

void leer(Stream &s, Entrada &e) {
    while (s.available()) {
        const char ch = s.read();
        if (ch == '!') { e.n = 0; e.larga = false; ejecutar("!"); continue; }
        if (ch != '\n' && ch != '\r') {
            if (e.n < sizeof e.texto - 1) e.texto[e.n++] = ch; else e.larga = true;
            continue;
        }
        e.texto[e.n] = 0;
        const bool larga = e.larga;
        e.n = 0; e.larga = false;
        ejecutar(larga ? "?" : e.texto);
    }
}

void setup() {
    hw.apagarMotores();
    hw.iniciar();
    iniciarLog();
    ConfigGuardada g;
    EEPROM.get(0, g);
    const bool guardada = desempaquetar(g, cfg);
    sal.println(F("\n=== CARRITO DIBUJANTE ==="));
    sal.println(guardada ? F("Ajustes: EEPROM") : F("Ajustes: de fabrica"));
    sal.println(F("Calibrando gyro, no mover..."));
    if (carro.iniciar()) sal.println(F("LISTO. 1, 2, 3 dibujan; h ayuda")); else informar(FALLO_IMU);
}

void loop() {
    carro.reposo();
    leer(Serial, porUsb);
    leer(hw.bt, porBt);
    if (telemetria && millis() - tTelemetria >= 250) {
        tTelemetria = millis();
        uint32_t l, r, cl, cr;
        hw.pulsos(l, r); hw.crudos(cl, cr);
        Serial.print(F("yaw:")); Serial.print(carro.yaw, 2);
        Serial.print(F("\tdps:")); Serial.print(carro.dps, 2);
        Serial.print(F("\tbordesL:")); Serial.print(l); Serial.print(F("\tbordesR:")); Serial.print(r);
        Serial.print(F("\tcrudosL:")); Serial.print(cl); Serial.print(F("\tcrudosR:")); Serial.print(cr);
        float g[3] = {0, 0, 0};
        hw.leerEjes(0x43, g);
        Serial.print(F("\tgx:")); Serial.print(g[0] / 32.8f, 1);
        Serial.print(F("\tgy:")); Serial.print(g[1] / 32.8f, 1);
        Serial.print(F("\tgz:")); Serial.println(g[2] / 32.8f, 1);
    }
}
