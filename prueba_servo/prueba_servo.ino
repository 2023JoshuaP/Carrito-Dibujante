// Prueba del servo del plumon (D4). Motores apagados.
// Monitor serie a 115200: escribe un angulo (0 a 180) y Enter.
#include <Servo.h>

const int PIN_SERVO = 4;
const int MS_POR_GRADO = 30;   // mas alto = mas lento

Servo brazo;
int angulo = 120;              // posicion inicial: plumon arriba

void moverA(int meta) {
    while (angulo != meta) {
        angulo += angulo < meta ? 1 : -1;
        brazo.write(angulo);
        delay(MS_POR_GRADO);
    }
}

void setup() {
    for (int p = 5; p <= 10; p++) { digitalWrite(p, LOW); pinMode(p, OUTPUT); }
    Serial.begin(115200);
    brazo.write(angulo);       // antes de attach, para que no salte a 90
    brazo.attach(PIN_SERVO);
    Serial.println("Escribe un angulo de 0 a 180");
}

void loop() {
    if (!Serial.available()) return;
    String texto = Serial.readStringUntil('\n');
    texto.trim();
    if (texto.length() == 0) return;
    int meta = texto.toInt();
    if (!isDigit(texto[0]) || meta > 180) { Serial.println("Angulo invalido"); return; }
    moverA(meta);
    Serial.print("Angulo: "); Serial.println(angulo);
}
