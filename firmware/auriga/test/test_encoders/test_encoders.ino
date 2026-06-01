#include <MeAuriga.h>

// Definir los motores usando la clase OnBoard (para Auriga)
// Slot1 y Slot2 suelen corresponder a los conectores de motores
MeEncoderOnBoard Encoder_1(SLOT1);
MeEncoderOnBoard Encoder_2(SLOT2);


void isr_process_encoder1(void) {
  if(digitalRead(Encoder_1.getPortB()) == 0) { Encoder_1.pulsePosPlus(); }
  else { Encoder_1.pulsePosMinus(); }
}

void isr_process_encoder2(void) {
  if(digitalRead(Encoder_2.getPortB()) == 0) { Encoder_2.pulsePosMinus(); } 
  else { Encoder_2.pulsePosPlus(); }
}

void setup() {
  Serial.begin(115200); // Velocidad alta para ROS 2
  
  // Inicializar interrupciones para los encoders
  attachInterrupt(Encoder_1.getIntNum(), isr_process_encoder1, RISING);
  attachInterrupt(Encoder_2.getIntNum(), isr_process_encoder2, RISING);

}

void loop() {
  // Pruebita: Imprimir posiciones de encoders cada 100ms
  // Si mueves las ruedas con la mano, estos números deben cambiar
  Serial.print("Encoder1: ");
  Serial.print(Encoder_1.getCurPos());
  Serial.print(" | Encoder2: ");
  Serial.println(Encoder_2.getCurPos());
  
  // Actualizar el bucle de control de los motores
  Encoder_1.loop();
  Encoder_2.loop();
  
  delay(100);
}