// Código para Arduino Due

void setup() {
  Serial.begin(115200);  // Iniciar comunicación serial
  while (!Serial) {
    ; // Esperar hasta que se abra el puerto (solo necesario en Due)
  }
  Serial.println("Arduino Due listo");
}

void loop() {
  // Enviar un mensaje cada segundo
  Serial.println("Dato desde Arduino Due");
  delay(1000);

  // Leer si hay datos enviados desde Python
  if (Serial.available()) {
    String comando = Serial.readStringUntil('\n');
    comando.trim(); // Eliminar espacios y saltos de línea
    Serial.print("Comando recibido: ");
    Serial.println(comando);
  }
}
