//Use de referencia el puente h grande ese que usamos para liz, recuerdalo cabron

#define IN1 8
#define IN2 9
#define ENA 7   

#define ENCODER_A 2
#define ENCODER_B 3

volatile long encoderPos = 0;  
int velocidad = 150;           
long objetivo = 0;           
int error = 0;

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);

  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENCODER_A), leerEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), leerEncoderB, CHANGE);

  Serial.println("Sistema iniciado");
}

void loop() {
  if (Serial.available()) {
    objetivo = Serial.parseInt();
    Serial.print("Nuevo objetivo: ");
    Serial.println(objetivo);
  }

  // Esto deberia funcionar como un control simple
  error = objetivo - encoderPos;
  int salida = constrain(error * 2, -255, 255);  // Ganancia igual a 2

  moverMotor(salida);

  Serial.print("Posición: ");
  Serial.print(encoderPos);
  Serial.print(" | Error: ");
  Serial.println(error);

  delay(50);
}

void moverMotor(int pwm) {
  if (pwm > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else if (pwm < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
  analogWrite(ENA, abs(pwm));
}

void leerEncoderA() {
  bool a = digitalRead(ENCODER_A);
  bool b = digitalRead(ENCODER_B);
  if (a == b) encoderPos++;
  else encoderPos--;
}

void leerEncoderB() {
  bool a = digitalRead(ENCODER_A);
  bool b = digitalRead(ENCODER_B);
  if (a != b) encoderPos++;
  else encoderPos--;
}
