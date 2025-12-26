// Código para Arduino Due que recibe coordenadas desde Python
String data = "";

void setup() {
  Serial.begin(115200);
  while (!Serial) ; // Esperar conexión serial
  Serial.println("Arduino listo para recibir datos STL");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      // línea completa recibida: formato "x,y,z"
      Serial.print("Recibido: ");
      Serial.println(data);

      // Aquí puedes procesar coordenadas:
      float x, y, z;
      sscanf(data.c_str(), "%f,%f,%f", &x, &y, &z);

      // Por ejemplo: mover motores según (x, y, z)
      // moverMotores(x, y, z);

      data = ""; // reiniciar buffer
    } else {
      data += c;
    }
  }
}
