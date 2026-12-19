
#include <Servo.h>
#include <SoftwareSerial.h>

SoftwareSerial BT(11, 12);

// ========================================
// PINES
// ========================================

// Motor izquierdo
const byte ENA = 6;
const byte IN1 = 9;
const byte IN2 = 8;

// Motor derecho
const byte ENB = 5;
const byte IN3 = 7;
const byte IN4 = 10;

// Servomotor
const byte SERVO_PIN = 4;

// ========================================
// CONFIGURACION Y CALIBRACION
// ========================================

const int POLARITY_L = -1;
const int POLARITY_R = 1;

// PWM inicial de cada motor
const int PWM_L = 125;
const int PWM_R = 125;
const int PWM_MAX = 170;

// Factores de conversion por calibrar
const float MS_POR_MM = 5.0;
const float MS_POR_GRADO_D = 10.0;
const float MS_POR_GRADO_I = 10.0;

// Posiciones del servo
const int LAPIZ_ARRIBA = 60;
const int LAPIZ_ABAJO = 120;

// Tiempos
const unsigned long SERVO_MS = 400;
const unsigned long PAUSA_MS = 150;
const unsigned long MAX_MOVEMENT_MS = 10000;

// Buffers de comunicacion
struct Entrada {
    char buffer[32];
    byte length = 0;
    bool overflow = false;
};

Entrada usbInput;
Entrada btInput;

// ========================================
// CLASE CARRO
// ========================================

class Carro {

private:

    Servo lapiz;

    void setMotor(byte en, byte in1, byte in2, int pwm) {
        pwm = constrain(pwm, -PWM_MAX, PWM_MAX);

        analogWrite(en, 0);

        digitalWrite(in1, pwm > 0 ? HIGH : LOW);
        digitalWrite(in2, pwm < 0 ? HIGH : LOW);

        analogWrite(en, abs(pwm));
    }

    void mover(int izquierda, int derecha) {
        setMotor(
            ENA, IN1, IN2,
            izquierda * POLARITY_L
        );

        setMotor(
            ENB, IN3, IN4,
            derecha * POLARITY_R
        );
    }

    bool emergencia(Stream &port) {
        bool stop = false;

        while (port.available()) {
            if (port.read() == '!') {
                stop = true;
            }
        }

        return stop;
    }

    bool esperar(unsigned long tiempo) {
        unsigned long inicio = millis();

        while (millis() - inicio < tiempo) {

            bool stopUSB = emergencia(Serial);
            bool stopBT = emergencia(BT);

            if (stopUSB || stopBT) {
                detener();
                return false;
            }

            delay(2);
        }

        return true;
    }

    bool movimiento(int izquierda,
                    int derecha,
                    float tiempo) {

        if (tiempo < 1 || tiempo > MAX_MOVEMENT_MS) {
            detener();
            return false;
        }

        mover(izquierda, derecha);

        bool resultado = esperar(
            (unsigned long)tiempo
        );

        detener();

        if (!resultado) {
            return false;
        }

        return esperar(PAUSA_MS);
    }

public:

    int pwmL = PWM_L;
    int pwmR = PWM_R;

    float msPorMM = MS_POR_MM;
    float msPorGradoD = MS_POR_GRADO_D;
    float msPorGradoI = MS_POR_GRADO_I;

    void begin() {

        pinMode(ENA, OUTPUT);
        pinMode(IN1, OUTPUT);
        pinMode(IN2, OUTPUT);

        pinMode(ENB, OUTPUT);
        pinMode(IN3, OUTPUT);
        pinMode(IN4, OUTPUT);

        detener();

        lapiz.attach(SERVO_PIN);
        lapiz.write(LAPIZ_ARRIBA);
    }

    void detener() {
        mover(0, 0);
    }

    bool avanzar(float mm) {
        return movimiento(
            pwmL,
            pwmR,
            mm * msPorMM
        );
    }

    bool retroceder(float mm) {
        return movimiento(
            -pwmL,
            -pwmR,
            mm * msPorMM
        );
    }

    bool girarDerecha(float grados) {
        return movimiento(
            pwmL,
            -pwmR,
            grados * msPorGradoD
        );
    }

    bool girarIzquierda(float grados) {
        return movimiento(
            -pwmL,
            pwmR,
            grados * msPorGradoI
        );
    }

    bool subirLapiz() {
        lapiz.write(LAPIZ_ARRIBA);
        return esperar(SERVO_MS);
    }

    bool bajarLapiz() {
        lapiz.write(LAPIZ_ABAJO);
        return esperar(SERVO_MS);
    }
};

// Crear objeto
Carro c;

// ========================================
// SECUENCIA AUTOMATICA
// ========================================

bool ejecutarRuta() {

    if (!c.subirLapiz()) return false;

    if (!c.avanzar(1000)) return false;

    if (!c.girarDerecha(90)) return false;

    if (!c.bajarLapiz()) return false;

    if (!c.avanzar(1000)) return false;

    if (!c.girarIzquierda(270)) return false;

    if (!c.subirLapiz()) return false;

    if (!c.avanzar(1000)) return false;

    if (!c.girarDerecha(90)) return false;

    if (!c.bajarLapiz()) return false;

    if (!c.avanzar(1000)) return false;

    return true;
}

// ========================================
// COMUNICACION USB Y BLUETOOTH
// ========================================

void report(const char* mensaje) {
    Serial.println(mensaje);
    BT.println(mensaje);
}

void printConfig(Stream &port) {

    port.println("=== CONFIGURACION ===");

    port.print("PWM izquierdo: ");
    port.println(c.pwmL);

    port.print("PWM derecho: ");
    port.println(c.pwmR);

    port.print("ms/mm: ");
    port.println(c.msPorMM, 3);

    port.print("ms/grado derecha: ");
    port.println(c.msPorGradoD, 3);

    port.print("ms/grado izquierda: ");
    port.println(c.msPorGradoI, 3);
}

void printMenu() {

    report("=== CARRO READY ===");

    report("w[num]: Avanzar mm");
    report("s[num]: Retroceder mm");

    report("izq[num]: Girar izquierda");
    report("der[num]: Girar derecha");

    report("u: Subir lapiz");
    report("j: Bajar lapiz");

    report("l[num]: PWM izquierdo");
    report("r[num]: PWM derecho");

    report("cm[num]: Calibrar ms/mm");
    report("ci[num]: Calibrar giro izq");
    report("cd[num]: Calibrar giro der");

    report("t: Ver configuracion");
    report("x: Ejecutar ruta");
    report("!: STOP");
}

// ========================================
// PROCESAMIENTO DE COMANDOS
// ========================================

void processCommand(char* cmd) {

    if (cmd[0] == '\0') return;

    bool resultado = false;

    // Comandos sin parametros

    if (strcmp(cmd, "u") == 0) {
        resultado = c.subirLapiz();
    }

    else if (strcmp(cmd, "j") == 0) {
        resultado = c.bajarLapiz();
    }

    else if (strcmp(cmd, "x") == 0) {
        report("Ejecutando ruta");
        resultado = ejecutarRuta();
    }

    else if (strcmp(cmd, "t") == 0) {
        printConfig(Serial);
        printConfig(BT);
        return;
    }

    else if (strcmp(cmd, "h") == 0) {
        printMenu();
        return;
    }

    // Comandos con parametros

    else {

        const char* numero;
        char accion;

        if (strncmp(cmd, "izq", 3) == 0) {
            accion = 'I';
            numero = cmd + 3;
        }

        else if (strncmp(cmd, "der", 3) == 0) {
            accion = 'D';
            numero = cmd + 3;
        }

        else if (strncmp(cmd, "cm", 2) == 0) {
            accion = 'M';
            numero = cmd + 2;
        }

        else if (strncmp(cmd, "ci", 2) == 0) {
            accion = 'C';
            numero = cmd + 2;
        }

        else if (strncmp(cmd, "cd", 2) == 0) {
            accion = 'G';
            numero = cmd + 2;
        }

        else if (
            cmd[0] == 'w' ||
            cmd[0] == 's' ||
            cmd[0] == 'l' ||
            cmd[0] == 'r'
        ) {
            accion = cmd[0];
            numero = cmd + 1;
        }

        else {
            report("Comando desconocido");
            return;
        }

        // Extraer el valor numerico
        char* end;

        float valor = strtod(numero, &end);

        if (
            end == numero ||
            *end != '\0' ||
            !isfinite(valor) ||
            valor <= 0
        ) {
            report("Valor invalido");
            return;
        }

        // Ejecutar accion

        switch (accion) {

            case 'w':
                resultado = c.avanzar(valor);
                break;

            case 's':
                resultado = c.retroceder(valor);
                break;

            case 'I':
                resultado = c.girarIzquierda(valor);
                break;

            case 'D':
                resultado = c.girarDerecha(valor);
                break;

            case 'l':

                if (valor > PWM_MAX || valor < 1) {
                    report("PWM fuera de rango");
                    return;
                }

                c.pwmL = (int)valor;
                printConfig(BT);
                printConfig(Serial);
                return;

            case 'r':

                if (valor > PWM_MAX || valor < 1) {
                    report("PWM fuera de rango");
                    return;
                }

                c.pwmR = (int)valor;
                printConfig(BT);
                printConfig(Serial);
                return;

            case 'M':
                c.msPorMM = valor;
                report("Calibracion distancia actualizada");
                return;

            case 'C':
                c.msPorGradoI = valor;
                report("Calibracion izquierda actualizada");
                return;

            case 'G':
                c.msPorGradoD = valor;
                report("Calibracion derecha actualizada");
                return;
        }
    }

    if (resultado) {
        report("OK");
    } else {
        report("Cancelado o fuera de rango");
    }
}

// ========================================
// LECTURA DE COMANDOS
// ========================================

void readCommands(Stream &port, Entrada &input) {

    while (port.available()) {

        char ch = port.read();

        // Parada inmediata
        if (ch == '!') {

            c.detener();

            usbInput.length = 0;
            usbInput.overflow = false;

            btInput.length = 0;
            btInput.overflow = false;

            report("STOP");
            continue;
        }

        // Ignorar retorno de carro
        if (ch == '\r') continue;

        // Fin del comando
        if (ch == '\n') {

            input.buffer[input.length] = '\0';

            bool valid = !input.overflow;

            input.length = 0;
            input.overflow = false;

            if (valid) {
                processCommand(input.buffer);
            } else {
                report("Comando demasiado largo");
            }
        }

        else {

            if (
                input.length <
                sizeof(input.buffer) - 1
            ) {
                input.buffer[input.length++] = ch;
            } else {
                input.overflow = true;
            }
        }
    }
}

// ========================================
// SETUP Y LOOP
// ========================================

void setup() {

    Serial.begin(9600);
    BT.begin(9600);

    c.begin();

    printMenu();
}

void loop() {

    readCommands(Serial, usbInput);
    readCommands(BT, btInput);
}
