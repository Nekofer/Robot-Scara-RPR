import numpy as np
import matplotlib.pyplot as plt
import serial
import time
import cv2
from cv2 import aruco
import threading
from dataclasses import dataclass
from typing import List, Tuple, Optional
import queue


@dataclass
class SafetyLimits:
    force_max: float = 5.0
    torque_max: float = 2.0
    current_max: float = 2.0
    velocity_max: float = 3.0


class SCARAGatoInteligente:
    def __init__(self, n_points=500, port='COM3', baudrate=115200, camera_index=0):
        self.n_points = n_points
        self.port = port
        self.baudrate = baudrate
        self.camera_index = camera_index
        self.ser = None
        self.cap = None

        # Configuración del robot
        self.L1 = 0.3
        self.L2 = 0.25
        self.Z_MIN = 0.05
        self.Z_MAX = 0.15
        self.GRIPPER_OPEN = 0
        self.GRIPPER_CLOSE = 90

        # Parámetros motores
        self.steps_per_rev = 200 * 16
        self.encoder_ppr = 1024
        self.lead_screw_pitch = 0.002

        # Seguridad
        self.safety = SafetyLimits()
        self.current_position = [0.0, 0.0, self.Z_MIN]
        self.force_readings = [0.0, 0.0, 0.0]
        self.system_ok = True

        # Tablero y juego
        self.tablero = {
            'A1': (0.10, 0.10), 'A2': (0.10, 0.00), 'A3': (0.10, -0.10),
            'B1': (0.00, 0.10), 'B2': (0.00, 0.00), 'B3': (0.00, -0.10),
            'C1': (-0.10, 0.10), 'C2': (-0.10, 0.00), 'C3': (-0.10, -0.10)
        }

        # Estado del juego
        self.estado_tablero = {celda: ' ' for celda in self.tablero.keys()}
        self.turno_actual = 'X'  # Robot siempre empieza
        self.juego_terminado = False
        self.ganador = None

        # Visión por computadora
        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
        self.aruco_params = aruco.DetectorParameters()
        self.marcadores_fichas = {
            'X': [1, 2, 3],  # IDs para fichas X
            'O': [4, 5, 6]  # IDs para fichas O
        }

        # Cola para comunicación entre hilos
        self.detection_queue = queue.Queue()
        self.move_queue = queue.Queue()

    # ===== CONEXIÓN Y SEGURIDAD =====
    def conectar_arduino(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            time.sleep(3)
            print(f" Conectado a Arduino Due en {self.port}")
            return self.verificar_estado()
        except Exception as e:
            print(f" Error conectando a Arduino: {e}")
            return False

    def inicializar_webcam(self):
        try:
            self.cap = cv2.VideoCapture(self.camera_index)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            time.sleep(2)

            # Verificar cámara
            ret, frame = self.cap.read()
            if ret:
                print("Webcam inicializada correctamente")
                return True
            else:
                print("Error inicializando webcam")
                return False
        except Exception as e:
            print(f"Error con webcam: {e}")
            return False

    # ===== ALGORITMO DE IA INVENCIBLE =====
    def evaluar_tablero(self):
        """Evalúa el tablero y retorna puntuación para IA"""
        lines = [
            # Horizontales
            ['A1', 'A2', 'A3'], ['B1', 'B2', 'B3'], ['C1', 'C2', 'C3'],
            # Verticales
            ['A1', 'B1', 'C1'], ['A2', 'B2', 'C2'], ['A3', 'B3', 'C3'],
            # Diagonales
            ['A1', 'B2', 'C3'], ['A3', 'B2', 'C1']
        ]

        score = 0

        for line in lines:
            values = [self.estado_tablero[cell] for cell in line]
            x_count = values.count('X')
            o_count = values.count('O')
            empty_count = values.count(' ')

            # Robot gana
            if x_count == 3:
                score += 100
            # Bloquear victoria humana
            elif o_count == 2 and empty_count == 1:
                score += 50
            # Crear línea de 2
            elif x_count == 2 and empty_count == 1:
                score += 10
            # Crear línea de 1
            elif x_count == 1 and empty_count == 2:
                score += 1
            # Bloquear línea humana
            elif o_count == 1 and empty_count == 2:
                score += 5

        return score

    def minimax(self, depth, is_maximizing, alpha=-float('inf'), beta=float('inf')):
        """Algoritmo Minimax con poda alpha-beta"""
        # Casos base
        winner = self.verificar_ganador()
        if winner == 'X':
            return 100 - depth
        elif winner == 'O':
            return -100 + depth
        elif self.tablero_lleno():
            return 0

        if is_maximizing:
            best_score = -float('inf')
            for cell in self.tablero.keys():
                if self.estado_tablero[cell] == ' ':
                    self.estado_tablero[cell] = 'X'
                    score = self.minimax(depth + 1, False, alpha, beta)
                    self.estado_tablero[cell] = ' '
                    best_score = max(score, best_score)
                    alpha = max(alpha, best_score)
                    if beta <= alpha:
                        break
            return best_score
        else:
            best_score = float('inf')
            for cell in self.tablero.keys():
                if self.estado_tablero[cell] == ' ':
                    self.estado_tablero[cell] = 'O'
                    score = self.minimax(depth + 1, True, alpha, beta)
                    self.estado_tablero[cell] = ' '
                    best_score = min(score, best_score)
                    beta = min(beta, best_score)
                    if beta <= alpha:
                        break
            return best_score

    def mejor_movimiento_ia(self):
        """Calcula el mejor movimiento para el robot usando Minimax"""
        best_score = -float('inf')
        best_move = None

        # Estrategia de apertura
        if self.contar_fichas() == 0:
            return 'B2'  # Siempre empezar en el centro

        for cell in self.tablero.keys():
            if self.estado_tablero[cell] == ' ':
                self.estado_tablero[cell] = 'X'
                score = self.minimax(0, False)
                self.estado_tablero[cell] = ' '

                if score > best_score:
                    best_score = score
                    best_move = cell

        return best_move

    def contar_fichas(self):
        return sum(1 for cell in self.estado_tablero.values() if cell != ' ')

    def verificar_ganador(self):
        lines = [
            ['A1', 'A2', 'A3'], ['B1', 'B2', 'B3'], ['C1', 'C2', 'C3'],
            ['A1', 'B1', 'C1'], ['A2', 'B2', 'C2'], ['A3', 'B3', 'C3'],
            ['A1', 'B2', 'C3'], ['A3', 'B2', 'C1']
        ]

        for line in lines:
            values = [self.estado_tablero[cell] for cell in line]
            if values[0] == values[1] == values[2] != ' ':
                return values[0]
        return None

    def tablero_lleno(self):
        return all(cell != ' ' for cell in self.estado_tablero.values())

    # ===== VISIÓN POR COMPUTADORA =====
    def detectar_fichas_webcam(self):
        """Detecta fichas en el tablero usando ArUco markers"""
        if not self.cap or not self.cap.isOpened():
            return False

        ret, frame = self.cap.read()
        if not ret:
            return False

        # Detectar marcadores ArUco
        corners, ids, _ = aruco.detectMarkers(frame, self.aruco_dict, parameters=self.aruco_params)

        if ids is not None:
            # Dibujar marcadores detectados
            frame = aruco.drawDetectedMarkers(frame, corners, ids)

            # Mapear posiciones de fichas
            nuevo_estado = self.estado_tablero.copy()
            fichas_detectadas = {'X': [], 'O': []}

            for i, marker_id in enumerate(ids.flatten()):
                # Determinar tipo de ficha
                if marker_id in self.marcadores_fichas['X']:
                    tipo_ficha = 'X'
                elif marker_id in self.marcadores_fichas['O']:
                    tipo_ficha = 'O'
                else:
                    continue

                # Determinar celda basado en posición del marcador
                center = corners[i][0].mean(axis=0)
                celda = self.mapear_posicion_a_celda(center)

                if celda:
                    nuevo_estado[celda] = tipo_ficha
                    fichas_detectadas[tipo_ficha].append(celda)

            # Actualizar estado del tablero
            self.estado_tablero = nuevo_estado
            self.detection_queue.put(fichas_detectadas)

        # Mostrar video
        cv2.imshow('Deteccion de Fichas - Robot SCARA', frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            return False

        return True

    def mapear_posicion_a_celda(self, pixel_pos):
        """Mapea posición de píxel a celda del tablero"""
        x, y = pixel_pos

        # Estos valores deben calibrarse según tu cámara
        if 100 < x < 300 and 100 < y < 300:
            return 'A1'
        elif 300 < x < 500 and 100 < y < 300:
            return 'A2'
        elif 500 < x < 700 and 100 < y < 300:
            return 'A3'
        elif 100 < x < 300 and 300 < y < 500:
            return 'B1'
        elif 300 < x < 500 and 300 < y < 500:
            return 'B2'
        elif 500 < x < 700 and 300 < y < 500:
            return 'B3'
        elif 100 < x < 300 and 500 < y < 700:
            return 'C1'
        elif 300 < x < 500 and 500 < y < 700:
            return 'C2'
        elif 500 < x < 700 and 500 < y < 700:
            return 'C3'

        return None

    def hilo_deteccion(self):
        """Hilo para detección continua de fichas"""
        while not self.juego_terminado:
            self.detectar_fichas_webcam()
            time.sleep(0.5)  # Reducir carga de CPU

    # ===== CONTROL DE GRIPPER =====
    def controlar_gripper(self, estado):
        """Controlar el gripper servo"""
        if estado == 'abrir':
            comando = f"GRIPPER {self.GRIPPER_OPEN}"
        else:  # cerrar
            comando = f"GRIPPER {self.GRIPPER_CLOSE}"

        return self.enviar_comando(comando)

    def colocar_ficha(self, celda, tipo_ficha):
        """Colocar ficha física en el tablero"""
        print(f"Colocando ficha {tipo_ficha} en {celda}")

        # Ir a posición de almacenamiento de fichas
        if tipo_ficha == 'X':
            almacen_x, almacen_y = (0.15, 0.15)  # Posición de fichas X
        else:
            almacen_x, almacen_y = (0.15, -0.15)  # Posición de fichas O

        # Recoger ficha
        self.mover_a_punto_seguro(almacen_x, almacen_y, self.Z_MIN, 2.0)
        self.controlar_gripper('abrir')
        self.mover_a_punto_seguro(almacen_x, almacen_y, self.Z_MAX, 1.0)
        self.controlar_gripper('cerrar')
        time.sleep(0.5)
        self.mover_a_punto_seguro(almacen_x, almacen_y, self.Z_MIN, 1.0)

        # Colocar ficha en celda
        x, y = self.tablero[celda]
        self.mover_a_punto_seguro(x, y, self.Z_MIN, 2.0)
        self.mover_a_punto_seguro(x, y, self.Z_MAX, 1.0)
        self.controlar_gripper('abrir')
        time.sleep(0.5)
        self.mover_a_punto_seguro(x, y, self.Z_MIN, 1.0)

        # Volver a home
        self.mover_a_punto_seguro(0, 0, self.Z_MIN, 2.0)

    # ===== SISTEMA DE TURNOS =====
    def manejar_turno_robot(self):
        """Manejar turno del robot"""
        print("\n Turno del ROBOT (X)")

        # Calcular mejor movimiento
        movimiento = self.mejor_movimiento_ia()
        print(f"💡 IA elige: {movimiento}")

        # Colocar ficha físicamente
        self.colocar_ficha(movimiento, 'X')

        # Actualizar estado interno
        self.estado_tablero[movimiento] = 'X'
        self.turno_actual = 'O'

        return movimiento

    def manejar_turno_humano(self):
        """Esperar y verificar movimiento humano"""
        print("\n Turno del HUMANO (O)")
        print("Coloca tu ficha O en el tablero...")

        estado_anterior = self.estado_tablero.copy()
        tiempo_espera = 0
        max_espera = 30  # segundos máximo

        while tiempo_espera < max_espera:
            # Verificar si humano hizo movimiento
            cambios = self.detectar_cambios_tablero(estado_anterior)
            if cambios and any(self.estado_tablero[celda] == 'O' for celda in cambios):
                print("Movimiento humano detectado")
                self.turno_actual = 'X'
                return True

            time.sleep(1)
            tiempo_espera += 1
            print(f"Esperando movimiento humano... {tiempo_espera}s")

        print("Tiempo de espera agotado")
        return False

    def detectar_cambios_tablero(self, estado_anterior):
        """Detectar cambios en el tablero"""
        cambios = []
        for celda in self.tablero.keys():
            if self.estado_tablero[celda] != estado_anterior[celda]:
                cambios.append(celda)
        return cambios

    # ===== FUNCIONES DE MOVIMIENTO (similares a anteriores) =====
    def enviar_comando(self, comando):
        if not self.system_ok:
            return False
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((comando + '\n').encode())
                time.sleep(0.05)
                return True
            except Exception as e:
                print(f"Error enviando comando: {e}")
                return False
        return False

    def cinematica_inversa(self, x, y, z):
        r = np.sqrt(x ** 2 + y ** 2)
        if r > (self.L1 + self.L2) or r < abs(self.L1 - self.L2):
            return None

        cos_q2 = (r ** 2 - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        cos_q2 = np.clip(cos_q2, -1, 1)
        q2 = np.arccos(cos_q2)

        alpha = np.arctan2(y, x)
        beta = np.arccos((self.L1 ** 2 + r ** 2 - self.L2 ** 2) / (2 * self.L1 * r))
        q1 = alpha - beta
        q3 = z

        return [q1, q2, q3]

    def mover_a_punto_seguro(self, x, y, z, duracion=3.0):
        if not self.system_ok:
            return False

        q_target = self.cinematica_inversa(x, y, z)
        if q_target is None:
            return False

        # Implementar movimiento seguro (similar a versión anterior)
        # ... código de movimiento seguro ...

        return True

    # ===== JUEGO PRINCIPAL =====
    def jugar_partida_completa(self):
        """Ejecutar partida completa con todos los sistemas"""
        if not self.conectar_arduino():
            return

        if not self.inicializar_webcam():
            print("⚠️  Continuando sin webcam...")

        # Inicializar robot
        print("Inicializando robot SCARA inteligente...")
        self.enviar_comando("INIT")
        time.sleep(3)

        # Iniciar hilo de detección
        if self.cap:
            detection_thread = threading.Thread(target=self.hilo_deteccion)
            detection_thread.daemon = True
            detection_thread.start()

        # Ir a home
        self.mover_a_punto_seguro(0, 0, self.Z_MIN, 3.0)
        self.controlar_gripper('abrir')

        print("\nINICIANDO PARTIDA DE GATO")
        print("Robot: X, Humano: O")
        print("El robot siempre empieza...")

        # Bucle principal del juego
        while not self.juego_terminado:
            self.mostrar_tablero()

            if self.turno_actual == 'X':
                # Turno del robot
                movimiento = self.manejar_turno_robot()
                print(f"Robot coloca X en {movimiento}")

            else:
                # Turno del humano
                if not self.manejar_turno_humano():
                    break

            # Verificar estado del juego
            self.verificar_estado_juego()
            time.sleep(1)

        # Finalizar juego
        self.finalizar_juego()

    def verificar_estado_juego(self):
        """Verificar si el juego ha terminado"""
        ganador = self.verificar_ganador()
        if ganador:
            self.juego_terminado = True
            self.ganador = ganador
            if ganador == 'X':
                print("¡EL ROBOT GANA!")
            else:
                print("¡EL HUMANO GANA!")
        elif self.tablero_lleno():
            self.juego_terminado = True
            print("¡EMPATE!")

        return self.juego_terminado

    def finalizar_juego(self):
        """Procedimiento de finalización"""
        print("\nPARTIDA TERMINADA")
        self.mostrar_tablero()

        if self.ganador:
            print(f"GANADOR: {'ROBOT' if self.ganador == 'X' else 'HUMANO 👤'}")

        # Volver a home
        self.mover_a_punto_seguro(0, 0, self.Z_MIN, 3.0)
        self.controlar_gripper('abrir')

        # Liberar recursos
        if self.cap:
            self.cap.release()
        cv2.destroyAllWindows()

        if self.ser:
            self.ser.close()

        print("Sistema apagado correctamente")

    def mostrar_tablero(self):
        print("\nTABLERO ACTUAL:")
        print("    1   2   3")
        print(f"A:  {self.estado_tablero['A1']} | {self.estado_tablero['A2']} | {self.estado_tablero['A3']}")
        print("   -----------")
        print(f"B:  {self.estado_tablero['B1']} | {self.estado_tablero['B2']} | {self.estado_tablero['B3']}")
        print("   -----------")
        print(f"C:  {self.estado_tablero['C1']} | {self.estado_tablero['C2']} | {self.estado_tablero['C3']}")
        print(f"Turno: {'ROBOT (X)' if self.turno_actual == 'X' else 'HUMANO (O)'}")


# Ejecutar el sistema completo
if __name__ == "__main__":
    robot = SCARAGatoInteligente(port='COM3', camera_index=0)

    print("=" * 50)
    print("       ROBOT SCARA - GATO")
    print("=" * 50)

    input("Presiona Enter para iniciar la partida...")
    robot.jugar_partida_completa()