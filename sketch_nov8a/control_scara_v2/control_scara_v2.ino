// Arduino Due - Control Robot SCARA Gato
#include <AccelStepper.h>
#include <Servo.h>

// Definición de pines
#define STEPPER1_STEP 2
#define STEPPER1_DIR 3
#define STEPPER2_STEP 4
#define STEPPER2_DIR 5
#define DC_MOTOR_PWM 6
#define DC_MOTOR_DIR1 7
#define DC_MOTOR_DIR2 8
#define GRIPPER_SERVO 9
#define LIMIT_SWITCH1 10
#define LIMIT_SWITCH2 11
#define EMERGENCY_STOP 12

// Objetos de control
AccelStepper stepper1(AccelStepper::DRIVER, STEPPER1_STEP, STEPPER1_DIR);
AccelStepper stepper2(AccelStepper::DRIVER, STEPPER2_STEP, STEPPER2_DIR);
Servo gripper;

// Variables de posición
float current_q1 = 0;  // Articulación revoluta 1 (rad)
float current_q2 = 0;  // Articulación prismática (mm)
float current_q3 = 0;  // Articulación revoluta 2 (rad)

// Límites de seguridad
const float Q1_MIN = -PI/2, Q1_MAX = PI/2;
const float Q2_MIN = 0, Q2_MAX = 200;  // mm
const float Q3_MIN = -PI, Q3_MAX = PI;

// Parámetros del robot SCARA
const float L1 = 150;  // mm - longitud eslabón 1
const float L2 = 150;  // mm - longitud eslabón 2

void setup() {
  Serial.begin(115200);
  
  // Configuración steppers
  stepper1.setMaxSpeed(1000);
  stepper1.setAcceleration(500);
  stepper2.setMaxSpeed(1000);
  stepper2.setAcceleration(500);
  
  // Configuración pines
  pinMode(DC_MOTOR_DIR1, OUTPUT);
  pinMode(DC_MOTOR_DIR2, OUTPUT);
  pinMode(LIMIT_SWITCH1, INPUT_PULLUP);
  pinMode(LIMIT_SWITCH2, INPUT_PULLUP);
  pinMode(EMERGENCY_STOP, INPUT_PULLUP);
  
  gripper.attach(GRIPPER_SERVO);
  gripper.write(0);  // Gripper cerrado
  
  // Homing al inicio
  performHoming();
}

void loop() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    processCommand(command);
  }
  
  // Verificación de seguridad
  checkSafety();
  
  // Ejecutar movimientos
  stepper1.run();
  stepper2.run();
}

void processCommand(String command) {
  if (command.startsWith("MOVE_TO")) {
    // Formato: MOVE_TO q1,q2,q3
    int firstComma = command.indexOf(',');
    int secondComma = command.indexOf(',', firstComma + 1);
    
    float target_q1 = command.substring(7, firstComma).toFloat();
    float target_q2 = command.substring(firstComma + 1, secondComma).toFloat();
    float target_q3 = command.substring(secondComma + 1).toFloat();
    
    moveToPosition(target_q1, target_q2, target_q3);
  }
  else if (command.startsWith("GRIPPER")) {
    int angle = command.substring(8).toInt();
    gripper.write(angle);
  }
  else if (command.startsWith("HOME")) {
    performHoming();
  }
}

void moveToPosition(float q1, float q2, float q3) {
  // Verificar límites de seguridad
  if (!isPositionSafe(q1, q2, q3)) {
    Serial.println("ERROR: Posición fuera de límites");
    return;
  }
  
  // Convertir a pasos (ejemplo - ajustar según tu hardware)
  long steps1 = radiansToSteps(q1 - current_q1);
  long steps2 = mmToSteps(q2 - current_q2);
  
  // Mover steppers
  stepper1.move(steps1);
  stepper2.move(steps2);
  
  // Mover motor DC (q3)
  moveDCMotor(q3);
  
  // Actualizar posición actual
  current_q1 = q1;
  current_q2 = q2;
  current_q3 = q3;
  
  Serial.println("MOVEMENT_COMPLETE");
}

void moveDCMotor(float target_angle) {
  float error = target_angle - current_q3;
  int pwmValue = constrain(abs(error) * 50, 0, 255);
  
  if (error > 0) {
    digitalWrite(DC_MOTOR_DIR1, HIGH);
    digitalWrite(DC_MOTOR_DIR2, LOW);
  } else {
    digitalWrite(DC_MOTOR_DIR1, LOW);
    digitalWrite(DC_MOTOR_DIR2, HIGH);
  }
  
  analogWrite(DC_MOTOR_PWM, pwmValue);
  delay(100);  // Tiempo para movimiento
  analogWrite(DC_MOTOR_PWM, 0);  // Frenar
}

void performHoming() {
  Serial.println("Iniciando homing...");
  
  // Homing para stepper1
  stepper1.setSpeed(-300);
  while(digitalRead(LIMIT_SWITCH1) == HIGH) {
    stepper1.runSpeed();
  }
  stepper1.setCurrentPosition(0);
  
  // Homing para stepper2
  stepper2.setSpeed(-300);
  while(digitalRead(LIMIT_SWITCH2) == HIGH) {
    stepper2.runSpeed();
  }
  stepper2.setCurrentPosition(0);
  
  current_q1 = 0;
  current_q2 = 0;
  current_q3 = 0;
  
  Serial.println("HOMING_COMPLETE");
}

bool isPositionSafe(float q1, float q2, float q3) {
  return (q1 >= Q1_MIN && q1 <= Q1_MAX &&
          q2 >= Q2_MIN && q2 <= Q2_MAX &&
          q3 >= Q3_MIN && q3 <= Q3_MAX);
}

void checkSafety() {
  if (digitalRead(EMERGENCY_STOP) == LOW) {
    emergencyStop();
  }
  
  if (digitalRead(LIMIT_SWITCH1) == LOW || digitalRead(LIMIT_SWITCH2) == LOW) {
    emergencyStop();
  }
}

void emergencyStop() {
  stepper1.stop();
  stepper2.stop();
  analogWrite(DC_MOTOR_PWM, 0);
  Serial.println("EMERGENCY_STOP");
  while(true) {
    delay(1000);  // Bloqueo hasta reset
  }
}

long radiansToSteps(float radians) {
  return (long)(radians * 3200 / (2 * PI));  // 3200 steps/revolution
}

long mmToSteps(float mm) {
  return (long)(mm * 200);  // 200 steps/mm
}