#include <MeAuriga.h>
#include <Wire.h>

// =========================================================
// 1. CONFIGURACIÓN DEL HARDWARE
// =========================================================
//SLOT1: derecho desde la perspectiva del robot
MeEncoderOnBoard MotorDer(SLOT1);
MeEncoderOnBoard MotorIzq(SLOT2);

MeGyro gyro_0(0, 0x69);

// Parámetros físicos del robot
const float R = 0.0325;  // Radio de rueda en metros
const float L = 0.160;   // Distancia entre ruedas en metros

// =========================================================
// 2. TEMPORIZACIÓN
// =========================================================

unsigned long tiempoAnteriorEnvio = 0;
const unsigned long intervaloEnvio = 2000;  // ms, 10 Hz

unsigned long ultimoComando = 0;
const unsigned long timeoutComando = 500;  // ms sin comandos antes de parar motores

// =========================================================
// 3. BUFFER SERIE NO BLOQUEANTE
// =========================================================

const byte MAX_MSG_LEN = 40;
char bufferSerie[MAX_MSG_LEN];
byte indiceBuffer = 0;

// =========================================================
// 4. INTERRUPCIONES DE ENCODER
// =========================================================

void isr_process_encoderDer(void) {
  if (digitalRead(MotorDer.getPortB()) == 0) {
    MotorDer.pulsePosPlus();
  } else {
    MotorDer.pulsePosMinus();
  }
}

void isr_process_encoderIzq(void) {
  if (digitalRead(MotorIzq.getPortB()) == 0) {
    MotorIzq.pulsePosMinus();
  } else {
    MotorIzq.pulsePosPlus();
  }
}

// =========================================================
// 5. PARAR MOTORES
// =========================================================

void pararMotores() {
  MotorDer.runSpeed(0);
  MotorIzq.runSpeed(0);
  //forzar parada
  MotorDer.setMotorPwm(0);
  MotorIzq.setMotorPwm(0);
}

// =========================================================
// 6. PROCESAR COMANDO "v,w"
// =========================================================
//
// Formato esperado:
//   0.10,0.00
//   0.00,1.20
//   -0.05,0.30
//
// v = velocidad lineal en m/s
// w = velocidad angular en rad/s
//

void procesarComando(char *mensaje) {
  char *coma = strchr(mensaje, ',');

  if (coma == NULL) {
    return;
  }

  *coma = '\0';

  char *parteLineal = mensaje;
  char *parteAngular = coma + 1;

  float v_lineal = atof(parteLineal);
  float v_angular = atof(parteAngular);


  // Cinemática diferencial inversa
  float v_izq_ms = v_lineal - (v_angular * (L / 2.0));
  float v_der_ms = v_lineal + (v_angular * (L / 2.0));
  // Conversión m/s -> RPM
  float rpm_izq = (v_izq_ms / (2.0 * PI * R)) * 60.0;
  float rpm_der = (v_der_ms / (2.0 * PI * R)) * 60.0;

  /*
  Serial.print(rpm_izq);
  Serial.print(",");
  Serial.print(rpm_der);
  */

  // Según montaje físico puede haber que invertir signos.
  MotorDer.runSpeed(rpm_izq);
  MotorIzq.runSpeed(-rpm_der);

  ultimoComando = millis();
}

// =========================================================
// 7. LECTURA SERIE NO BLOQUEANTE
// =========================================================

void leerSerie() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\r') {
      // Ignorar retorno de carro
      continue;
    }

    if (c == '\n') {
      // Fin de mensaje
      bufferSerie[indiceBuffer] = '\0';

      if (indiceBuffer > 0) {
        procesarComando(bufferSerie);
      }

      indiceBuffer = 0;
    } else {
      // Añadir carácter al buffer si cabe
      if (indiceBuffer < MAX_MSG_LEN - 1) {
        bufferSerie[indiceBuffer] = c;
        indiceBuffer++;
      } else {
        // Mensaje demasiado largo: descartar
        indiceBuffer = 0;
      }
    }
  }
}

// =========================================================
// 8. SETUP
// =========================================================

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);

  // Pequeña pausa útil durante desarrollo.
  // Si sospechas que esto ayuda al upload, puedes subirlo a 2000 o 3000 ms.
  delay(500);

  // Configuración de encoders.
  //
  // IMPORTANTE:
  // Estos valores son de ejemplo. Hay que ajustarlos a tus motores reales.
  //
  MotorDer.setPulse(9);
  MotorDer.setRatio(39.267);
  MotorDer.setSpeedPid(0.18, 0, 0);
  //
  MotorIzq.setPulse(9);
  MotorIzq.setRatio(39.267);
  MotorIzq.setSpeedPid(0.18, 0, 0);

  attachInterrupt(MotorDer.getIntNum(), isr_process_encoderDer, RISING);
  attachInterrupt(MotorIzq.getIntNum(), isr_process_encoderIzq, RISING);

  gyro_0.begin();

  pararMotores();
  ultimoComando = millis();
}

// =========================================================
// 9. LOOP PRINCIPAL
// =========================================================

void loop() {
  // 1. Leer comandos sin bloquear
  leerSerie();

  // 2. Watchdog: si no llegan comandos, parar
  if (millis() - ultimoComando > timeoutComando) {
    pararMotores();
  }

  // 3. Actualizar control de motores y gyro
  MotorDer.loop();
  MotorIzq.loop();
  gyro_0.update();

  // 4. Enviar sensores cada 100 ms
  unsigned long tiempoActual = millis();

  if (tiempoActual - tiempoAnteriorEnvio >= intervaloEnvio) {
    tiempoAnteriorEnvio = tiempoActual;

    float grados_der = MotorDer.getCurPos();
    float grados_izq = MotorIzq.getCurPos();
    float angulo_z = gyro_0.getAngleZ();
    
    Serial.print(grados_izq);
    Serial.print(",");
    Serial.print(grados_der);
    Serial.print(",");
    Serial.println(angulo_z);
  }
}
