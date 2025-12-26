int ledPin = 13;

void setup() {
  pinMode(ledPin, OUTPUT);
  Serial.begin(115200);
  while (!Serial) {
    ; // Esperar a que se abra el puerto (solo en placas con puerto nativo)
  }
  Serial.println("Arduino listo para recibir datos");
}

void loop() {
  if (Serial.available()) {
    char dato = Serial.read();

    if (dato == '1') {
      digitalWrite(ledPin, HIGH); // Enciende LED
      Serial.println("Cara detectada → LED encendido");
    } 
    else if (dato == '0') {
      digitalWrite(ledPin, LOW);  // Apaga LED
      Serial.println("Sin cara → LED apagado");
    }
  }
}
