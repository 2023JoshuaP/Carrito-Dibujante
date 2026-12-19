// g++ -O2 -std=gnu++11 -Wall -Wextra -Wno-misleading-indentation -I../carrito pruebas.cpp -o pruebas && ./pruebas
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include "Comandos.h"
#include "FiltroEncoder.h"
#include "Vertical.h"
#include "Config.h"
#include "Carro.h"
#include "Figuras.h"
#include "simulador.h"

static int fallos = 0, total = 0;
#define OK(c) do { ++total; if (!(c)) { ++fallos; printf("FALLA %s:%d  %s\n", __func__, __LINE__, #c); } } while (0)
static bool cerca(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// ---------- comandos ----------
static void comando(const char *s, Accion a, float v = 0) {
    Comando c = interpretar(s);
    ++total;
    if (c.accion != a || !cerca(c.valor, v, 1e-3)) {
        ++fallos; printf("FALLA comando '%s' -> accion %d valor %f\n", s, (int)c.accion, c.valor);
    }
}
static void pruebaComandos() {
    comando("w1000", AVANZAR, 1000);
    comando("  W 350.5 \r", AVANZAR, 350.5);
    comando("s350", RETROCEDER, 350);
    comando("izq 90", IZQUIERDA, 90);
    comando("der50", DERECHA, 50);
    comando("u", SUBIR); comando("j", BAJAR);
    comando("v170", VELOCIDAD, 170);
    comando("1", FIGURA, 1); comando("2", FIGURA, 2); comando("3", FIGURA, 3);
    comando("of-35", OFFSET, -35);
    comando("!", PARAR);
    comando("", NADA); comando("  \r", NADA);
    comando("4", INVALIDO); comando("w", INVALIDO); comando("w-5", INVALIDO);
    comando("w10x", INVALIDO); comando("u5", INVALIDO); comando("hola", INVALIDO);
    comando("w1.2.3", INVALIDO); comando("w99999", INVALIDO); comando("v500", INVALIDO);
    comando("izq0", INVALIDO);
}

// ---------- encoder ----------
// Ruido como el medido en el carro: al cruzar un borde la salida oscila y cambia de a poco.
static uint32_t contar(double msPorBorde, double zona) {
    std::mt19937 g(3); std::uniform_real_distribution<double> u(0, 1);
    FiltroEncoder f; f.iniciar(false); bool nivel = false; double t = 0;
    for (int i = 0; i < 400; i++, nivel = !nivel, t -= msPorBorde)
        for (; t < msPorBorde; t += 1.024) {
            double p = zona > 0 ? std::min(1.0, t / (zona * msPorBorde)) : 1;
            f.muestrear(u(g) < p ? !nivel : nivel);
        }
    return f.cuenta;
}
static void pruebaFiltroEncoder() {
    for (double ms : {11.0, 15.0, 30.0, 100.0}) {
        OK(cerca(contar(ms, 0), 400, 1));
        uint32_t n = contar(ms, 0.3); ++total;
        if (!cerca(n, 400, 12)) { ++fallos; printf("FALLA encoder ruidoso a %.0f ms: %u de 400\n", ms, (unsigned)n); }
    }
    FiltroEncoder f; f.iniciar(true);               // picos sueltos en reposo
    for (int i = 0; i < 1000; i++) f.muestrear(i % 10 != 0);
    OK(f.cuenta == 0);
}

// ---------- montaje de la IMU ----------
static void pruebaVertical() {
    Vertical v;                                     // sin medir: eje Z, como antes
    OK(cerca(v.giro(1, 2, 3), 3, 1e-4));
    // El mismo giro de 100 grados/s debe leerse igual con cualquier montaje.
    const float m[][3] = {{0, 0, 1}, {1, 0, 0}, {0, -1, 0}, {0.6f, 0, 0.8f}, {0, 0, -1}};
    for (auto &a : m) {
        OK(v.medir(a[0] * 16384, a[1] * 16384, a[2] * 16384));
        OK(cerca(v.giro(a[0] * 100, a[1] * 100, a[2] * 100), 100, 0.1));
    }
    OK(v.medir(0.6f * 16384, 0, 0.8f * 16384) && cerca(v.inclinacion(), 36.87, 0.1));
    OK(!v.medir(0, 0, 0)); OK(!v.medir(32767, 32767, 0));   // lectura absurda: conserva la anterior
    OK(cerca(v.inclinacion(), 36.87, 0.1));
}

// ---------- configuracion ----------
static void pruebaConfig() {
    Config c; OK(c.velocidad == 170); OK(c.offsetLapiz == -40);   // medido en el carro
    ConfigGuardada g = empaquetar(c); Config d; d.velocidad = 1;
    OK(desempaquetar(g, d) && d.velocidad == 170);
    g.config.asimetria ^= 1; OK(!desempaquetar(g, d));
    memset((void *)&g, 0xFF, sizeof g); OK(!desempaquetar(g, d));
}

// ---------- movimiento ----------
static void pruebaRecta() {
    for (int dir = -1; dir <= 1; dir += 2) {
        Simulador s; Config c; Carro<Simulador> carro(s, c); carro.iniciar();
        OK(carro.avanzar(dir * 1000.0f) == SIN_ERROR);
        OK(cerca(s.x, dir * 1000, 12)); OK(cerca(s.y, 0, 12)); OK(cerca(s.yaw * 57.2958, 0, 4));
        OK(s.uL == 0 && s.uR == 0); OK(s.pwmMaxVisto <= PWM_MAX);
    }
}
static void pruebaGiros() {
    const float angulos[] = {90, -90, 270, -50, 15, 360};
    for (float a : angulos) {
        Simulador s; Config c; Carro<Simulador> carro(s, c); carro.iniciar();
        OK(carro.girar(a) == SIN_ERROR);
        ++total;
        if (!cerca(s.yaw * 57.2958, a, 3)) { ++fallos; printf("FALLA giro %.0f -> %.2f\n", a, s.yaw * 57.2958); }
        OK(s.giroMax < 900);     // dentro del rango +-1000 grados/s elegido
    }
}
static void pruebaSeguridad() {
    { Simulador s; s.motorLMuerto = true; Config c; Carro<Simulador> k(s, c); k.iniciar();
      uint32_t t0 = s.ms(); OK(k.avanzar(1000) == MOTOR_SIN_PULSOS); OK(s.uL == 0 && s.uR == 0); OK(s.ms() - t0 < 3000); }
    { Simulador s; Config c; Carro<Simulador> k(s, c); k.iniciar(); s.imuRoto = true;
      OK(k.avanzar(1000) == FALLO_IMU); OK(s.uL == 0 && s.uR == 0); OK(std::fabs(s.x) < 60); }
    { Simulador s; s.imuRoto = true; Config c; Carro<Simulador> k(s, c); OK(!k.iniciar());
      OK(k.avanzar(100) == FALLO_IMU); OK(s.bordesL == 0 && s.vL == 0); }
    { Simulador s; s.pararEnMs = 4000; Config c; Carro<Simulador> k(s, c); k.iniciar();
      OK(k.avanzar(3000) == PARADO); OK(s.uL == 0 && s.uR == 0); OK(s.x < 2500); }
    { Simulador s; s.imuDespiertaMs = 150; Config c; Carro<Simulador> k(s, c); OK(k.iniciar()); }
    // IMU caida que vuelve: la siguiente orden recalibra sola y funciona.
    { Simulador s; s.imuRoto = true; Config c; Carro<Simulador> k(s, c); k.iniciar(); s.imuRoto = false;
      OK(k.avanzar(200) == SIN_ERROR); OK(cerca(s.x, 200, 15)); }
    // La bajada de tension de los motores reinicia la IMU: se sigue con los encoders.
    for (float a : {90.0f, -90.0f, 270.0f}) { Simulador s; s.imuSeReinicia = true; Config c; Carro<Simulador> k(s, c); k.iniciar();
      OK(k.girar(a) == SIN_ERROR); ++total;
      if (!cerca(s.yaw * 57.2958, a, 8)) { ++fallos; printf("FALLA giro %.0f con cortes de IMU -> %.1f\n", a, s.yaw * 57.2958); } }
    { Simulador s; s.imuSeReinicia = true; Config c; Carro<Simulador> k(s, c); k.iniciar();
      OK(dibujar(k, 2, 1.0f) == SIN_ERROR); }
    // Giroscopio que lee de menos: debe cortar por los encoders en vez de girar sin fin.
    for (double f : {0.0, 0.1, 0.3}) { Simulador s; s.signoGiro = f; Config c; Carro<Simulador> k(s, c); k.iniciar();
      OK(k.girar(90) == GIRO_NO_COINCIDE); OK(std::fabs(s.yaw * 57.3) < 260); OK(s.uL == 0 && s.uR == 0); }
    { Simulador s; Config c; Carro<Simulador> k(s, c); k.iniciar(); k.girar(90);
      OK(cerca(k.giroEncoders(), 90, 12)); }
    { Simulador s; s.signoGiro = -1; Config c; Carro<Simulador> k(s, c); k.iniciar();
      OK(k.girar(90) == GIRO_INVERTIDO); OK(std::fabs(s.yaw * 57.3) < 70); }
}

// ---------- figuras: distancia entre lo dibujado y el ideal ----------
static double distSeg(Punto p, Punto a, Punto b) {
    double dx = b.x - a.x, dy = b.y - a.y, t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy);
    t = std::max(0.0, std::min(1.0, t));
    return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}
static std::vector<Punto> ideal(int n, float esc, double off) {
    std::vector<Punto> v;
    if (n == 1) { for (int i = 0; i <= 360; i++) { double a = i * M_PI / 180, R = RADIO_CIRCULO_MM * esc;
        
        // el centro queda sobre la perpendicular al eje de ruedas, no al plumon
        v.push_back({-off + R * std::sin(a), std::sqrt(R * R - off * off) - R * std::cos(a)}); } return v; }
    uint8_t k = numVertices(n);
    for (uint8_t i = 0; i < k; i++) { Vertice q = vertice(n, i), o = vertice(n, 0);
        v.push_back({(q.y - o.y) * esc, -(q.x - o.x) * esc}); }
    return v;
}
static void svg(const Simulador &s, const std::string &f, const std::vector<Punto> &id) {
    std::ofstream o(f);
    o << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='-450 -520 900 800' width='900' height='800'><rect x='-450' y='-520' width='900' height='800' fill='white'/>";
    auto linea = [&](const std::vector<Punto> &v, const char *st) {
        o << "<polyline fill='none' " << st << " points='"; for (auto &p : v) o << -p.y << "," << -p.x << " "; o << "'/>"; };
    linea(id, "stroke='#f99' stroke-width='2'");
    for (auto &t : s.trazos) linea(t, "stroke='black' stroke-width='5' stroke-linecap='round'");
    o << "</svg>";
}
static void pruebaFiguras() {
    double peorGlobal = 0;
    for (int n = 1; n <= 3; n++) for (double off : {0.0, 60.0, -40.0}) for (int variante = 0; variante < 4; variante++) {
        Simulador s; s.gen.seed(100 + variante);
        if (variante == 1) { s.gananciaL = 5.5; s.gananciaR = 7.8; }
        if (variante == 2) { s.gananciaL = 8.5; s.gananciaR = 7; s.tauFrenoL = 0.12; s.tauFrenoR = 0.07; s.rugosidad = 15; }
        if (variante == 3) { s.arranqueL = 125; s.arranqueR = 140; s.gananciaL = 5; s.gananciaR = 4.5; }
        s.offsetLapiz = off; Config c; c.offsetLapiz = (float)off;
        Carro<Simulador> k(s, c); k.iniciar();
        Error e = dibujar(k, n, 1.0f); OK(e == SIN_ERROR);
        // origen: posicion inicial del plumon
        for (auto &t : s.trazos) for (auto &p : t) p.x -= off;
        auto id = ideal(n, 1.0f, off); double peor = 0;
        for (auto &t : s.trazos) for (auto &p : t) { double m = 1e9;
            for (size_t i = 1; i < id.size(); i++) m = std::min(m, distSeg(p, id[i - 1], id[i])); peor = std::max(peor, m); }
        double cob = 0;   // que no falte ningun vertice
        if (n > 1) for (auto &q : id) { double m = 1e9; for (auto &t : s.trazos) for (auto &p : t) m = std::min(m, std::hypot(p.x - q.x, p.y - q.y)); cob = std::max(cob, m); }
        if (n == 1) OK(s.trazos.size() == 5);
        ++total; peorGlobal = std::max(peorGlobal, peor);
        if (peor > 20 || cob > 20) { ++fallos; printf("FALLA figura %d off %.0f var %d: desvio %.1f mm, vertice %.1f mm, error %d\n", n, off, variante, peor, cob, (int)e); }
        OK(!s.lapizAbajo());   // termina con el plumon arriba
        if (variante == 1 && off == -40) svg(s, "figura" + std::to_string(n) + ".svg", id);
        if (variante == 0 && off == 0) printf("figura %d: %.0f s, desvio max %.1f mm\n", n, s.t / 1e6, peor);
    }
    printf("desvio maximo en todas las variantes: %.1f mm\n", peorGlobal);
}

// La secuencia del profesor es un cuadrado de 1 m: lados 1 y 3 sin tinta, 2 y 4 con tinta.
static void pruebaRuta() {
    Simulador s; Config c; Carro<Simulador> k(s, c); k.iniciar();
    k.preparar(); k.lapiz(true);                // el plumon quedo abajo de antes
    OK(rutaProfesor(k) == SIN_ERROR);
    OK(cerca(s.x, 0, 40)); OK(cerca(s.y, 0, 40));   // 4 m recorridos
    bool tintaDeMas = false, lado2 = false, lado4 = false;
    for (auto &t : s.trazos) for (auto &p : t) {
        if (p.x > 100 && p.x < 900) tintaDeMas = true;
        if (p.y < -400 && p.y > -600) (p.x > 500 ? lado2 : lado4) = true;
    }
    OK(!tintaDeMas); OK(lado2); OK(lado4);
    OK(s.lapizAbajo());             // como el original, termina abajo
}

static void pruebaServo() {
    Simulador s; Config c; Carro<Simulador> k(s, c); k.iniciar();
    OK(!s.lapizAbajo());                        // al encender, levantado
    for (bool bajar : {true, false}) {
        uint32_t t = s.ms(); k.preparar(); OK(k.lapiz(bajar));
        OK(s.lapizAbajo() == bajar);
        OK(s.ms() - t >= 10 * SERVO_MS_POR_GRADO);      // lento: 10 grados
    }
    OK(s.saltoServo <= 1);                      // grado a grado, sin saltos
    // Cambiar el angulo de una posicion se nota al repetir la misma orden.
    k.lapiz(true); c.angAbajo = 70; k.lapiz(true); OK(s.angServo == 70);
    // El plumon se puede probar aunque la IMU no responda; avanzar no.
    Simulador r; r.imuRoto = true; Carro<Simulador> q(r, c); q.iniciar();
    OK(q.moverLapiz(true) == SIN_ERROR); OK(r.lapizAbajo());
    OK(q.avanzar(100) == FALLO_IMU);
}

int main() {
    pruebaServo();
    pruebaRuta(); pruebaVertical();
    pruebaComandos(); pruebaFiltroEncoder(); pruebaConfig();
    pruebaRecta(); pruebaGiros(); pruebaSeguridad(); pruebaFiguras();
    printf("%d comprobaciones, %d fallos\n", total, fallos);
    return fallos != 0;
}
