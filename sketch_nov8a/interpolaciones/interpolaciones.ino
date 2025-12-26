// Robot SCARA Inteligente - Con Gripper - CODIGO COMPLETO
// Arduino Due

#include <AccelStepper.h>
#include <Servo.h>

// Pines motores paso a paso
#define STEP1_PIN 2
#define DIR1_PIN 3
#define STEP2_PIN 4
#define DIR2_PIN 5

// Motor CD (prismático)
#define MOTORCD_PWM 6
#define MOTORCD_DIR1 7
#define MOTORCD_DIR2 8

// Gripper Servo
#define GRIPPER_PIN 9

// Encoders
#define ENCODER1_A 10
#define ENCODER1_B 11
#define ENCODER2_A 12
#define ENCODER2_B 13
#define ENCODER3_A 14
#define ENCODER3_B 15

// Sensores
#define FORCE1_PIN A0
#define FORCE2_PIN A1
#define FORCE3_PIN A2
#define CURRENT1_PIN A3
#define CURRENT2_PIN A4
#define CURRENT3_PIN A5

// LEDs
#define LED_OK 22
#define LED_ERROR 23
#define LED_TURNO 24

// Motores y servo
AccelStepper stepper1(AccelStepper::DRIVER, STEP1_PIN, DIR1_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, STEP2_PIN, DIR2_PIN);
Servo gripper;

// Variables
volatile long encoder1_pos = 0, encoder2_pos = 0, encoder3_pos = 0;
float force1 = 0, force2 = 0, force3 = 0;
float current1 = 0, current2 = 0, current3 = 0;

// Configuración
const int STEPS_PER_REV = 200 * 16;
const int ENCODER_PPR = 1024;
const float MAX_FORCE = 5.0;
const float MAX_CURRENT = 2.0;
const int MAX_SPEED = 1000;

bool system_ok = true;
bool emergency_stop = false;
int gripper_pos = 0; // 0=abierto, 90=cerrado

// ===== CONFIGURACIÓN INICIAL =====
void setup() {
  Serial.begin(115200);
  
  // Configurar motores paso a paso
  stepper1.setMaxSpeed(MAX_SPEED);
  stepper1.setAcceleration(1000);
  stepper2.setMaxSpeed(MAX_SPEED);
  stepper2.setAcceleration(1000);
  
  // Configurar pines motor CD
  pinMode(MOTORCD_PWM, OUTPUT);
  pinMode(MOTORCD_DIR1, OUTPUT);
  pinMode(MOTORCD_DIR2, OUTPUT);
  
  // Configurar encoders
  pinMode(ENCODER1_A, INPUT_PULLUP);
  pinMode(ENCODER1_B, INPUT_PULLUP);
  pinMode(ENCODER2_A, INPUT_PULLUP);
  pinMode(ENCODER2_B, INPUT_PULLUP);
  pinMode(ENCODER3_A, INPUT_PULLUP);
  pinMode(ENCODER3_B, INPUT_PULLUP);
  
  // Attach interrupts para encoders
  attachInterrupt(digitalPinToInterrupt(ENCODER1_A), readEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER2_A), readEncoder2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER3_A), readEncoder3, CHANGE);
  
  // Gripper
  gripper.attach(GRIPPER_PIN);
  gripper.write(0); // Abrir al inicio
  
  // LEDs
  pinMode(LED_OK, OUTPUT);
  pinMode(LED_ERROR, OUTPUT);
  pinMode(LED_TURNO, OUTPUT);
  
  // Estado inicial
  digitalWrite(LED_OK, HIGH);
  digitalWrite(LED_ERROR, LOW);
  digitalWrite(LED_TURNO, LOW);
  
  Serial.println("READY");
}

// ===== BUCLE PRINCIPAL =====
void loop() {
  monitorSafety();
  
  if (Serial.available() && !emergency_stop) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    processCommand(command);
  }
  
  if (system_ok && !emergency_stop) {
    stepper1.run();
    stepper2.run();
  }
  
  updateLEDs();
}

// ===== PROCESAMIENTO DE COMANDOS =====
void processCommand(String cmd) {
  if (cmd == "INIT") {
    initializeSystem();
  }
  else if (cmd == "STATUS") {
    Serial.println("OK");
  }
  else if (cmd == "READ_SENSORS") {
    readAllSensors();
  }
  else if (cmd == "EMERGENCY_STOP") {
    emergencyStop();
  }
  else if (cmd.startsWith("MOVE")) {
    int firstSpace = cmd.indexOf(' ');
    int secondSpace = cmd.indexOf(' ', firstSpace + 1);
    int thirdSpace = cmd.indexOf(' ', secondSpace + 1);
    
    if (firstSpace != -1 && secondSpace != -1 && thirdSpace != -1) {
      long target1 = cmd.substring(firstSpace + 1, secondSpace).toInt();
      long target2 = cmd.substring(secondSpace + 1, thirdSpace).toInt();
      int pwm3 = cmd.substring(thirdSpace + 1).toInt();
      
      moveToPosition(target1, target2, pwm3);
      Serial.println("MOVING");
    }
  }
  else if (cmd.startsWith("GRIPPER")) {
    int spaceIndex = cmd.indexOf(' ');
    if (spaceIndex != -1) {
      int angle = cmd.substring(spaceIndex + 1).toInt();
      controlGripper(angle);
      Serial.println("GRIPPER_OK");
    }
  }
  else {
    Serial.println("UNKNOWN_COMMAND");
  }
}

// ===== CONTROL DE GRIPPER =====
void controlGripper(int angle) {
  angle = constrain(angle, 0, 90);
  
  // Movimiento suave del gripper
  int current_angle = gripper.read();
  int step = (angle > current_angle) ? 1 : -1;
  
  for (int pos = current_angle; pos != angle; pos += step) {
    gripper.write(pos);
    delay(15);
  }
  
  gripper.write(angle);
  gripper_pos = angle;
  delay(300); // Tiempo para estabilizar
}

// ===== INICIALIZACIÓN DEL SISTEMA =====
void initializeSystem() {
  if (checkSensors()) {
    moveToPosition(0, 0, 0);
    controlGripper(0); // Abrir gripper
    Serial.println("INIT_OK");
    system_ok = true;
  } else {
    Serial.println("INIT_ERROR");
    system_ok = false;
  }
}

// ===== VERIFICACIÓN DE SENSORES =====
bool checkSensors() {
  readAllSensors();
  
  // Verificar que los sensores estén en rangos normales
  if (force1 > MAX_FORCE || force2 > MAX_FORCE || force3 > MAX_FORCE) {
    Serial.println("SENSOR_ERROR: Fuerza excedida");
    return false;
  }
  if (current1 > MAX_CURRENT || current2 > MAX_CURRENT || current3 > MAX_CURRENT) {
    Serial.println("SENSOR_ERROR: Corriente excedida");
    return false;
  }
  
  // Verificar que los encoders estén respondiendo
  if (encoder1_pos == 0 && encoder2_pos == 0 && encoder3_pos == 0) {
    // Podría indicar problema con encoders
    Serial.println("WARNING: Encoders en cero");
  }
  
  return true;
}

// ===== LECTURA DE SENSORES =====
void readAllSensors() {
  // Leer sensores de fuerza (convertir ADC a Newtons)
  force1 = (analogRead(FORCE1_PIN) * (5.0 / 1023.0) - 2.5) * 2.0;  // Escalado apropiado
  force2 = (analogRead(FORCE2_PIN) * (5.0 / 1023.0) - 2.5) * 2.0;
  force3 = (analogRead(FORCE3_PIN) * (5.0 / 1023.0) - 2.5) * 2.0;
  
  // Leer sensores de corriente
  current1 = analogRead(CURRENT1_PIN) * (5.0 / 1023.0) * 0.5;  // Escalar según sensor
  current2 = analogRead(CURRENT2_PIN) * (5.0 / 1023.0) * 0.5;
  current3 = analogRead(CURRENT3_PIN) * (5.0 / 1023.0) * 0.5;
  
  // Aplicar filtro para reducir ruido
  force1 = applyLowPassFilter(force1, 0.1);
  force2 = applyLowPassFilter(force2, 0.1);
  force3 = applyLowPassFilter(force3, 0.1);
  
  // Enviar datos por serial
  Serial.print("SENSORS:");
  Serial.print(force1, 2); Serial.print(",");
  Serial.print(force2, 2); Serial.print(",");
  Serial.print(force3, 2); Serial.print(":");
  Serial.print(current1, 2); Serial.print(",");
  Serial.print(current2, 2); Serial.print(",");
  Serial.print(current3, 2); Serial.print(":");
  Serial.print(encoder1_pos); Serial.print(",");
  Serial.print(encoder2_pos); Serial.print(",");
  Serial.print(encoder3_pos);
  Serial.println();
}

// ===== FILTRO PARA SENSORES =====
float applyLowPassFilter(float new_value, float alpha) {
  static float filtered_value = 0;
  filtered_value = alpha * new_value + (1 - alpha) * filtered_value;
  return filtered_value;
}

// ===== MONITOREO DE SEGURIDAD =====
void monitorSafety() {
  static unsigned long last_sensor_read = 0;
  
  // Leer sensores cada 100ms
  if (millis() - last_sensor_read > 100) {
    readAllSensors();
    last_sensor_read = millis();
    
    // Verificar límites de seguridad
    if (abs(force1) > MAX_FORCE || abs(force2) > MAX_FORCE || abs(force3) > MAX_FORCE) {
      emergencyStop();
      Serial.println("SAFETY: Límite de fuerza excedido");
    }
    
    if (current1 > MAX_CURRENT || current2 > MAX_CURRENT || current3 > MAX_CURRENT) {
      emergencyStop();
      Serial.println("SAFETY: Límite de corriente excedido");
    }
  }
}

// ===== PARO DE EMERGENCIA =====
void emergencyStop() {
  emergency_stop = true;
  
  // Detener motores inmediatamente
  stepper1.stop();
  stepper2.stop();
  analogWrite(MOTORCD_PWM, 0);
  
  // Abrir gripper por seguridad
  controlGripper(0);
  
  // Activar LED de error
  digitalWrite(LED_ERROR, HIGH);
  digitalWrite(LED_OK, LOW);
  digitalWrite(LED_TURNO, LOW);
  
  Serial.println("EMERGENCY_STOP_ACTIVATED");
}

// ===== MOVIMIENTO A POSICIÓN =====
void moveToPosition(long target1, long target2, int pwm3) {
  if (emergency_stop) {
    Serial.println("ERROR: Sistema en paro de emergencia");
    return;
  }
  
  // Mover motores paso a paso
  stepper1.moveTo(target1);
  stepper2.moveTo(target2);
  
  // Mover motor CD
  moveDCMotor(pwm3);
  
  Serial.print("MOVING_TO: ");
  Serial.print(target1);
  Serial.print(", ");
  Serial.print(target2);
  Serial.print(", ");
  Serial.println(pwm3);
}

// ===== CONTROL MOTOR CD =====
void moveDCMotor(int pwm) {
  pwm = constrain(pwm, 0, 255);
  
  // Determinar dirección
  if (pwm > 0) {
    digitalWrite(MOTORCD_DIR1, HIGH);
    digitalWrite(MOTORCD_DIR2, LOW);
  } else {
    digitalWrite(MOTORCD_DIR1, LOW);
    digitalWrite(MOTORCD_DIR2, HIGH);
  }
  
  // Control suave del motor CD
  int current_pwm = 0;
  int target_pwm = abs(pwm);
  int step = (target_pwm > current_pwm) ? 1 : -1;
  
  for (int i = current_pwm; i != target_pwm; i += step) {
    analogWrite(MOTORCD_PWM, i);
    delay(10);
  }
  
  analogWrite(MOTORCD_PWM, target_pwm);
}

// ===== ACTUALIZACIÓN DE LEDs =====
void updateLEDs() {
  // LED OK (verde) - Sistema operativo
  digitalWrite(LED_OK, system_ok && !emergency_stop);
  
  // LED Error (rojo) - Problemas
  digitalWrite(LED_ERROR, !system_ok || emergency_stop);
  
  // LED Turno (amarillo) - Parpadea cuando está listo
  static unsigned long lastBlink = 0;
  static bool ledState = false;
  
  if (system_ok && !emergency_stop) {
    if (millis() - lastBlink > 500) {
      ledState = !ledState;
      digitalWrite(LED_TURNO, ledState);
      lastBlink = millis();
    }
  } else {
    digitalWrite(LED_TURNO, LOW);
  }
}

// ===== HANDLERS DE ENCODERS =====
void readEncoder1() {
  int b = digitalRead(ENCODER1_B);
  if (digitalRead(ENCODER1_A) == digitalRead(ENCODER1_B)) {
    encoder1_pos--;
  } else {
    encoder1_pos++;
  }
}

void readEncoder2() {
  int b = digitalRead(ENCODER2_B);
  if (digitalRead(ENCODER2_A) == digitalRead(ENCODER2_B)) {
    encoder2_pos--;
  } else {
    encoder2_pos++;
  }
}

void readEncoder3() {
  int b = digitalRead(ENCODER3_B);
  if (digitalRead(ENCODER3_A) == digitalRead(ENCODER3_B)) {
    encoder3_pos--;
  } else {
    encoder3_pos++;
  }
}

// ===== FUNCIÓN DE RESET =====
void resetSystem() {
  emergency_stop = false;
  system_ok = true;
  
  // Resetear posiciones
  encoder1_pos = 0;
  encoder2_pos = 0;
  encoder3_pos = 0;
  
  // Ir a posición cero
  moveToPosition(0, 0, 0);
  controlGripper(0);
  
  Serial.println("SYSTEM_RESET");
}