#include <MeAuriga.h>
#include <Wire.h>

// =========================================================
// 1. CONFIGURACIÓN DEL HARDWARE
// =========================================================

MeEncoderOnBoard Encoder_1(SLOT1);
MeEncoderOnBoard Encoder_2(SLOT2);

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

void isr_process_encoder1(void) {
  if (digitalRead(Encoder_1.getPortB()) == 0) {
    Encoder_1.pulsePosPlus();
  } else {
    Encoder_1.pulsePosMinus();
  }
}

void isr_process_encoder2(void) {
  if (digitalRead(Encoder_2.getPortB()) == 0) {
    Encoder_2.pulsePosMinus();
  } else {
    Encoder_2.pulsePosPlus();
  }
}

// =========================================================
// 5. PARAR MOTORES
// =========================================================

void pararMotores() {
  Encoder_1.runSpeed(0);
  Encoder_2.runSpeed(0);
  //por si lo anterior no es suficiente
  Encoder_1.setMotorPwm(0);
  Encoder_2.setMotorPwm(0)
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

  Serial.print(rpm_izq);
  Serial.print(",");
  Serial.print(rpm_der);

  // Según montaje físico puede haber que invertir signos.
  Encoder_1.runSpeed(rpm_izq);
  Encoder_2.runSpeed(-rpm_der);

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
  Encoder_1.setPulse(9);
  Encoder_1.setRatio(39.267);
  Encoder_1.setSpeedPid(0.18, 0, 0);
  //
  Encoder_2.setPulse(9);
  Encoder_2.setRatio(39.267);
  Encoder_2.setSpeedPid(0.18, 0, 0);

  attachInterrupt(Encoder_1.getIntNum(), isr_process_encoder1, RISING);
  attachInterrupt(Encoder_2.getIntNum(), isr_process_encoder2, RISING);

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
  Encoder_1.loop();
  Encoder_2.loop();
  gyro_0.update();

  // 4. Enviar sensores cada 100 ms
  unsigned long tiempoActual = millis();

  if (tiempoActual - tiempoAnteriorEnvio >= intervaloEnvio) {
    tiempoAnteriorEnvio = tiempoActual;

    float grados_izq = Encoder_1.getCurPos();
    float grados_der = Encoder_2.getCurPos();
    float angulo_z = gyro_0.getAngleZ();
    
    Serial.print(grados_izq);
    Serial.print(",");
    Serial.print(grados_der);
    Serial.print(",");
    Serial.println(angulo_z);
  }
}
