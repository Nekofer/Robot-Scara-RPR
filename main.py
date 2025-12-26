import serial
import time
import cv2

puerto = "COM3"
baudrate = 115200

try:
    arduino = serial.Serial(puerto, baudrate, timeout=1)
    time.sleep(2)
    print("Conectado al Arduino Due en", puerto)
except:
    print("Error al conectar con el Arduino.")
    arduino = None

face_cascade = cv2.CascadeClassifier('haarcascade_frontalface_default.xml')

cap = cv2.VideoCapture(1)
if not cap.isOpened():
    print("No se pudo abrir la cámara.")
    exit()

while True:
    ret, img = cap.read()
    if not ret:
        print("Error al capturar imagen.")
        break

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    faces = face_cascade.detectMultiScale(gray, 1.1, 4)

    for (x, y, w, h) in faces:
        cv2.rectangle(img, (x, y), (x + w, y + h), (255, 0, 0), 2)

    cv2.imshow('Deteccion Facial', img)

    if arduino:
        if len(faces) > 0:
            arduino.write(b'1')
        else:
            arduino.write(b'0')

    k = cv2.waitKey(30)
    if k == 27:
        break

cap.release()
cv2.destroyAllWindows()

if arduino:
    arduino.close()
    print("Conexión cerrada")
