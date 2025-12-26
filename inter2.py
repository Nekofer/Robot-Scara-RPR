import cv2
import numpy as np
import serial
import time
import math
from enum import Enum
import threading
from collections import deque

class Player(Enum):
    EMPTY = 0
    HUMAN = 1
    ROBOT = 2

class TicTacToe:
    def __init__(self):
        self.board = [[Player.EMPTY for _ in range(3)] for _ in range(3)]
        self.current_player = Player.HUMAN
        self.game_over = False
        self.winner = None

    def make_move(self, row, col, player):
        if self.board[row][col] == Player.EMPTY and not self.game_over:
            self.board[row][col] = player
            return True
        return False

    def check_winner(self):
        # Verificar filas y columnas
        for i in range(3):
            if self.board[i][0] == self.board[i][1] == self.board[i][2] != Player.EMPTY:
                return self.board[i][0]
            if self.board[0][i] == self.board[1][i] == self.board[2][i] != Player.EMPTY:
                return self.board[0][i]

        # Verificar diagonales
        if self.board[0][0] == self.board[1][1] == self.board[2][2] != Player.EMPTY:
            return self.board[0][0]
        if self.board[0][2] == self.board[1][1] == self.board[2][0] != Player.EMPTY:
            return self.board[0][2]

        # Verificar empate
        if all(self.board[i][j] != Player.EMPTY for i in range(3) for j in range(3)):
            return Player.EMPTY  # Empate

        return None

    def is_full(self):
        return all(self.board[i][j] != Player.EMPTY for i in range(3) for j in range(3))

class SCARARobot:
    def __init__(self, port='COM3', baudrate=115200):
        try:
            self.ser = serial.Serial(port, baudrate, timeout=1)
            time.sleep(2)  # Esperar inicialización
        except:
            print("Error: No se pudo conectar al Arduino")
            self.ser = None

        # Parámetros del robot SCARA RPR
        self.L1 = 150  # mm
        self.L2 = 150  # mm

        # Posiciones del tablero (coordenadas cartesianas)
        self.board_positions = {
            (0, 0): (75, 75, 0), (0, 1): (150, 75, 0), (0, 2): (225, 75, 0),
            (1, 0): (75, 150, 0), (1, 1): (150, 150, 0), (1, 2): (225, 150, 0),
            (2, 0): (75, 225, 0), (2, 1): (150, 225, 0), (2, 2): (225, 225, 0)
        }

        # Posición de descanso
        self.home_position = (150, 150, 100)

    def inverse_kinematics(self, x, y, z):
        """Cinemática inversa para robot SCARA RPR"""
        # Para SCARA RPR: q1 = ángulo base, q2 = desplazamiento prismático, q3 = ángulo codo

        # Calcular q1 (ángulo base)
        q1 = math.atan2(y, x)

        # Calcular distancia al punto en plano XY
        distance_xy = math.sqrt(x ** 2 + y ** 2)

        # Para SCARA simple, q2 es la coordenada z (altura)
        q2 = z

        # q3 es el ángulo del efector (para orientación)
        q3 = 0  # Podemos ajustar esto según necesidad

        return q1, q2, q3

    def cubic_interpolation(self, start, end, num_points=50):
        """Interpolación cúbica para movimiento suave"""
        points = []
        for i in range(num_points + 1):
            t = i / num_points
            # Interpolación cúbica
            h00 = 2 * t ** 3 - 3 * t ** 2 + 1
            h10 = t ** 3 - 2 * t ** 2 + t
            h01 = -2 * t ** 3 + 3 * t ** 2
            h11 = t ** 3 - t ** 2

            # Asumimos velocidad inicial y final cero
            start_vel = [0, 0, 0]
            end_vel = [0, 0, 0]

            x = (h00 * start[0] + h10 * start_vel[0] +
                 h01 * end[0] + h11 * end_vel[0])
            y = (h00 * start[1] + h10 * start_vel[1] +
                 h01 * end[1] + h11 * end_vel[1])
            z = (h00 * start[2] + h10 * start_vel[2] +
                 h01 * end[2] + h11 * end_vel[2])

            points.append((x, y, z))
        return points

    def move_to_position(self, x, y, z):
        """Mover a posición cartesiana usando interpolación cúbica"""
        if self.ser is None:
            print("Robot no conectado")
            return

        # Obtener posición actual (asumida)
        current_pos = self.home_position

        # Generar trayectoria interpolada
        trajectory = self.cubic_interpolation(current_pos, (x, y, z))

        # Ejecutar movimiento punto por punto
        for point in trajectory:
            q1, q2, q3 = self.inverse_kinematics(point[0], point[1], point[2])
            command = f"MOVE_TO{q1:.3f},{q2:.3f},{q3:.3f}\n"
            self.ser.write(command.encode())
            time.sleep(0.02)  # Pequeña pausa entre puntos

        # Esperar confirmación
        response = self.ser.readline().decode().strip()
        if response != "MOVEMENT_COMPLETE":
            print(f"Error en movimiento: {response}")

    def place_marker(self, row, col, player):
        """Colocar marca en posición del tablero"""
        if (row, col) not in self.board_positions:
            print("Posición inválida")
            return False

        # Posición del tablero
        board_pos = self.board_positions[(row, col)]

        # Mover a posición de preparación
        prep_pos = (board_pos[0], board_pos[1], board_pos[2] + 50)
        self.move_to_position(*prep_pos)

        # Abrir gripper
        self.open_gripper()

        # Bajar al tablero
        self.move_to_position(*board_pos)

        # Cerrar gripper (simular colocación)
        self.close_gripper()

        # Subir
        self.move_to_position(*prep_pos)

        # Volver a home
        self.move_to_position(*self.home_position)

        return True

    def open_gripper(self):
        if self.ser:
            self.ser.write(b"GRIPPER 90\n")
            time.sleep(0.5)

    def close_gripper(self):
        if self.ser:
            self.ser.write(b"GRIPPER 0\n")
            time.sleep(0.5)

    def go_home(self):
        self.move_to_position(*self.home_position)

class ComputerVision:
    def __init__(self):
        self.cap = cv2.VideoCapture(0)
        self.board_corners = None
        self.calibrated = False

    def calibrate_board(self, frame):
        """Calibrar posición del tablero en la imagen"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners = cv2.goodFeaturesToTrack(gray, 100, 0.01, 10)

        if corners is not None:
            corners = np.int0(corners)
            # Encontrar los 4 puntos extremos
            if len(corners) >= 4:
                self.board_corners = self.find_board_corners(corners)
                self.calibrated = True
                return True
        return False

    def find_board_corners(self, corners):
        """Encontrar las esquinas del tablero"""
        # Implementación simplificada
        points = corners.reshape(-1, 2)
        rect = np.zeros((4, 2), dtype="float32")

        s = points.sum(axis=1)
        rect[0] = points[np.argmin(s)]
        rect[2] = points[np.argmax(s)]

        diff = np.diff(points, axis=1)
        rect[1] = points[np.argmin(diff)]
        rect[3] = points[np.argmax(diff)]

        return rect

    def detect_move(self, frame):
        """Detectar movimiento del jugador humano"""
        if not self.calibrated:
            return None

        # Convertir a HSV para mejor detección de colores
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Detectar X (rojo)
        lower_red = np.array([0, 120, 70])
        upper_red = np.array([10, 255, 255])
        mask_red = cv2.inRange(hsv, lower_red, upper_red)

        # Detectar O (azul)
        lower_blue = np.array([100, 150, 0])
        upper_blue = np.array([140, 255, 255])
        mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)

        # Dividir el tablero en 9 regiones
        cells = self.divide_board_cells()

        moves = []
        for i, cell in enumerate(cells):
            row, col = i // 3, i % 3

            # Contar píxeles rojos y azules en cada celda
            red_pixels = np.sum(mask_red[cell[1]:cell[3], cell[0]:cell[2]])
            blue_pixels = np.sum(mask_blue[cell[1]:cell[3], cell[0]:cell[2]])

            if red_pixels > 1000:  # Umbral para X
                moves.append((row, col, Player.HUMAN))
            elif blue_pixels > 1000:  # Umbral para O
                moves.append((row, col, Player.ROBOT))

        return moves if moves else None

    def divide_board_cells(self):
        """Dividir el tablero en 9 celdas"""
        cells = []
        if self.board_corners is not None:
            width = 300  # Ancho del tablero en píxeles
            height = 300  # Alto del tablero en píxeles

            for i in range(3):
                for j in range(3):
                    x1 = j * width // 3
                    y1 = i * height // 3
                    x2 = (j + 1) * width // 3
                    y2 = (i + 1) * height // 3
                    cells.append((x1, y1, x2, y2))
        return cells

class MinimaxAI:
    def __init__(self, player):
        self.player = player
        self.opponent = Player.HUMAN if player == Player.ROBOT else Player.ROBOT

    def get_best_move(self, game):
        """Obtener mejor movimiento usando Minimax"""
        best_score = float('-inf')
        best_move = None

        for i in range(3):
            for j in range(3):
                if game.board[i][j] == Player.EMPTY:
                    game.board[i][j] = self.player
                    score = self.minimax(game, 0, False)
                    game.board[i][j] = Player.EMPTY

                    if score > best_score:
                        best_score = score
                        best_move = (i, j)

        return best_move

    def minimax(self, game, depth, is_maximizing):
        """Algoritmo Minimax"""
        winner = game.check_winner()

        if winner == self.player:
            return 10 - depth
        elif winner == self.opponent:
            return depth - 10
        elif game.is_full():
            return 0

        if is_maximizing:
            best_score = float('-inf')
            for i in range(3):
                for j in range(3):
                    if game.board[i][j] == Player.EMPTY:
                        game.board[i][j] = self.player
                        score = self.minimax(game, depth + 1, False)
                        game.board[i][j] = Player.EMPTY
                        best_score = max(score, best_score)
            return best_score
        else:
            best_score = float('inf')
            for i in range(3):
                for j in range(3):
                    if game.board[i][j] == Player.EMPTY:
                        game.board[i][j] = self.opponent
                        score = self.minimax(game, depth + 1, True)
                        game.board[i][j] = Player.EMPTY
                        best_score = min(score, best_score)
            return best_score

class GameController:
    def __init__(self):
        self.robot = SCARARobot()
        self.cv = ComputerVision()
        self.game = TicTacToe()
        self.ai = MinimaxAI(Player.ROBOT)
        self.running = True

    def setup(self):
        """Configuración inicial"""
        print("Inicializando sistema...")

        # Calibrar cámara
        print("Calibrando cámara. Presione 'c' cuando el tablero esté visible...")
        while True:
            ret, frame = self.cv.cap.read()
            if not ret:
                continue

            cv2.imshow('Calibración', frame)
            key = cv2.waitKey(1) & 0xFF

            if key == ord('c'):
                if self.cv.calibrate_board(frame):
                    print("Calibración exitosa!")
                    break
                else:
                    print("Error en calibración. Intente nuevamente.")

            elif key == ord('q'):
                self.running = False
                return

        cv2.destroyAllWindows()

        # Ir a posición inicial
        self.robot.go_home()

    def run(self):
        """Bucle principal del juego"""
        print("Juego iniciado! Presione 't' para cambiar turno, 'q' para salir")

        last_moves = set()

        while self.running:
            ret, frame = self.cv.cap.read()
            if not ret:
                continue

            # Mostrar estado del juego
            self.display_game_state(frame)
            cv2.imshow('Tic Tac Toe', frame)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('q'):
                break

            elif key == ord('t'):
                self.change_turn()

            elif self.game.current_player == Player.HUMAN:
                # Detectar movimiento humano
                moves = self.cv.detect_move(frame)
                if moves:
                    for move in moves:
                        if move not in last_moves:
                            row, col, player = move
                            if player == Player.HUMAN and self.game.make_move(row, col, player):
                                print(f"Humano juega en ({row}, {col})")
                                self.check_game_state()
                                last_moves.add(move)
                                break

            elif self.game.current_player == Player.ROBOT and not self.game.game_over:
                # Turno del robot
                print("Turno del robot...")
                move = self.ai.get_best_move(self.game)
                if move and self.game.make_move(move[0], move[1], Player.ROBOT):
                    print(f"Robot juega en {move}")
                    self.robot.place_marker(move[0], move[1], Player.ROBOT)
                    self.check_game_state()

            # Limitar frecuencia de actualización
            time.sleep(0.1)

        self.cleanup()

    def change_turn(self):
        """Cambiar turno manualmente"""
        if self.game.current_player == Player.HUMAN:
            self.game.current_player = Player.ROBOT
            print("Turno cambiado a: ROBOT")
        else:
            self.game.current_player = Player.HUMAN
            print("Turno cambiado a: HUMANO")

    def check_game_state(self):
        """Verificar estado del juego"""
        winner = self.game.check_winner()
        if winner:
            self.game.game_over = True
            if winner == Player.EMPTY:
                print("¡Empate!")
            else:
                print(f"¡Ganador: {winner.name}!")
        else:
            # Cambiar turno
            if self.game.current_player == Player.HUMAN:
                self.game.current_player = Player.ROBOT
            else:
                self.game.current_player = Player.HUMAN
            print(f"Turno de: {self.game.current_player.name}")

    def display_game_state(self, frame):
        """Mostrar estado del juego en la imagen"""
        # Dibujar tablero
        cv2.putText(frame, f"Turno: {self.game.current_player.name}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)

        if self.game.game_over:
            winner_text = "Empate!" if self.game.winner == Player.EMPTY else f"Ganador: {self.game.winner.name}"
            cv2.putText(frame, winner_text, (10, 70),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

    def cleanup(self):
        """Limpieza final"""
        self.cv.cap.release()
        cv2.destroyAllWindows()
        if self.robot.ser:
            self.robot.ser.close()
        print("Juego terminado")


if __name__ == "__main__":
    controller = GameController()
    controller.setup()
    controller.run()