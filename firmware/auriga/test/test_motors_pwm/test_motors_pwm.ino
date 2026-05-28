#include <MeAuriga.h>

// Instanciar los motores (Puertos 1 y 2)
MeEncoderOnBoard Motor_Izq(SLOT1);
MeEncoderOnBoard Motor_Der(SLOT2);

// --- PARÁMETROS FÍSICOS DEL ROBOT (Calibración) ---
// L: Distancia entre el centro de la rueda izquierda y la derecha en metros.
// En el mBot Ranger suele ser de unos 15 cm.
const float L = 0.15; 

// Velocidad máxima que alcanza el robot a PWM 255 (en metros/segundo).
// Un valor seguro para empezar es 0.5 m/s.
const float MAX_VEL_MPS = 0.5; 

// --- VARIABLES DE SEGURIDAD (Watchdog) ---
long lastCmdTime = 0;
const int TIMEOUT_MS = 500; // Medio segundo de tolerancia


//Encoders
long ticks_I, ticks_D;


void setup() {
  // Iniciar el puerto serie a alta velocidad para reducir latencia
  Serial.begin(115200);
}

void loop() {
  // 1. RECEPCIÓN DE DATOS POR SERIAL
  if (Serial.available() > 0) {
    // Leer hasta el salto de línea (\n)
    String data = Serial.readStringUntil('\n');
    
    // Buscar la coma que separa lineal de angular
    int commaIndex = data.indexOf(',');

    if (commaIndex > 0) {
      // Extraer los valores en coma flotante
      float v = data.substring(0, commaIndex).toFloat();       // Velocidad lineal (m/s)
      float w = data.substring(commaIndex + 1).toFloat();  // Velocidad angular (rad/s)

      // 2. CINEMÁTICA INVERSA (Robot Diferencial)
      // Calcula qué velocidad necesita cada rueda para cumplir el comando
      float v_izq = v - (w * L / 2.0);
      float v_der = v + (w * L / 2.0);

      // 3. MAPEO A PWM
      int pwm_izq = mapearVelocidad(v_izq);
      int pwm_der = mapearVelocidad(v_der);

      // 4. APLICAR A LOS MOTORES
      Motor_Izq.setMotorPwm(-pwm_izq); 
      Motor_Der.setMotorPwm(pwm_der);

			long ticks_I = Motor_Izq.getCurPos();
	    long ticks_D = Motor_Der.getCurPos();
	
	    // Formato compatible con el Serial Plotter de Arduino
	    Serial.print(ticks_I);
	    Serial.print(",");
	    Serial.println(ticks_D);
	
      // Actualizar el temporizador de seguridad
      lastCmdTime = millis();
    }
  }

  // 5. SISTEMA DE SEGURIDAD (Watchdog)
  // Si ROS 2 se cuelga o el cable USB se suelta, el robot DEBE parar.
  if (millis() - lastCmdTime > TIMEOUT_MS) {
    Motor_Izq.setMotorPwm(0);
    Motor_Der.setMotorPwm(0);
  }
}

// Función auxiliar para convertir m/s a un valor PWM (-255 a 255)
int mapearVelocidad(float v_mps) {
  // Saturar la velocidad si ROS pide más de lo que el robot puede dar
  if (v_mps > MAX_VEL_MPS) v_mps = MAX_VEL_MPS;
  if (v_mps < -MAX_VEL_MPS) v_mps = -MAX_VEL_MPS;

  // Regla de 3: Convertir el rango de m/s al rango PWM
  // Ej: Si pide 0.25 m/s y el max es 0.5 m/s, mandará 127 de PWM.
  return (int)((v_mps / MAX_VEL_MPS) * 255.0);
}