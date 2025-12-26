import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from mpl_toolkits.mplot3d import Axes3D
import math
from enum import Enum
import time
import threading
from collections import deque


class Player(Enum):
    EMPTY = 0
    HUMAN = 1
    ROBOT = 2


class TicTacToe:
    def __init__(self):
        self.reset_game()

    def reset_game(self):
        self.board = [[Player.EMPTY for _ in range(3)] for _ in range(3)]
        self.current_player = Player.HUMAN
        self.game_over = False
        self.winner = None

    def make_move(self, row, col, player):
        if self.game_over:
            return False

        if 0 <= row < 3 and 0 <= col < 3 and self.board[row][col] == Player.EMPTY:
            self.board[row][col] = player

            # Verificar si hay ganador después del movimiento
            self.winner = self.check_winner()
            if self.winner is not None:
                self.game_over = True
            elif self.is_full():
                self.game_over = True
                self.winner = Player.EMPTY
            else:
                # Cambiar turno solo si el juego no ha terminado
                self.current_player = Player.ROBOT if player == Player.HUMAN else Player.HUMAN

            return True
        return False

    def check_winner(self):
        # Verificar filas
        for i in range(3):
            if self.board[i][0] != Player.EMPTY and self.board[i][0] == self.board[i][1] == self.board[i][2]:
                return self.board[i][0]

        # Verificar columnas
        for j in range(3):
            if self.board[0][j] != Player.EMPTY and self.board[0][j] == self.board[1][j] == self.board[2][j]:
                return self.board[0][j]

        # Verificar diagonal principal
        if self.board[0][0] != Player.EMPTY and self.board[0][0] == self.board[1][1] == self.board[2][2]:
            return self.board[0][0]

        # Verificar diagonal secundaria
        if self.board[0][2] != Player.EMPTY and self.board[0][2] == self.board[1][1] == self.board[2][0]:
            return self.board[0][2]

        return None

    def is_full(self):
        return all(self.board[i][j] != Player.EMPTY for i in range(3) for j in range(3))

    def get_available_moves(self):
        moves = []
        for i in range(3):
            for j in range(3):
                if self.board[i][j] == Player.EMPTY:
                    moves.append((i, j))
        return moves

    def display_board(self):
        symbols = {Player.EMPTY: ' ', Player.HUMAN: 'X', Player.ROBOT: 'O'}
        print("\n" + "=" * 40)
        print("TABLERO ACTUAL:")
        print("  0   1   2")
        for i in range(3):
            row = [symbols[self.board[i][j]] for j in range(3)]
            print(f"{i} {row[0]} | {row[1]} | {row[2]}")
            if i < 2:
                print("  --+---+--")

        if self.game_over:
            if self.winner == Player.EMPTY:
                print("\n*** ¡EMPATE! ***")
            else:
                print(f"\n*** ¡GANADOR: {'HUMANO' if self.winner == Player.HUMAN else 'ROBOT'}! ***")
        else:
            print(f"\nPróximo turno: {'HUMANO' if self.current_player == Player.HUMAN else 'ROBOT'}")
        print("=" * 40)


class SCARASimulator:
    def __init__(self):
        # Parámetros del robot SCARA RPR (en mm)
        self.L1 = 150  # Longitud del primer eslabón
        self.L2 = 150  # Longitud del segundo eslabón
        self.base_height = 100  # Altura de la base

        # Estado actual del robot
        self.current_q = np.array([0.0, 0.0, 0.0])  # [q1, q2, q3] en rad, mm, rad
        self.current_pos = np.array([150.0, 150.0, 100.0])  # Posición cartesiana [x, y, z]

        # Para animación
        self.animation_trajectory = []
        self.animation_index = 0
        self.is_animating = False
        self.animation_callback = None
        self.animation_speed = 0.05  # segundos entre frames

        # Límites de las articulaciones
        self.q_limits = {
            'min': np.array([-np.pi / 2, 0, -np.pi]),  # [rad, mm, rad]
            'max': np.array([np.pi / 2, 200, np.pi])  # [rad, mm, rad]
        }

        # Historial de movimientos
        self.trajectory_history = []
        self.marker_history = []

        # Configuración de visualización
        self.fig = None
        self.ax = None
        self.animation_event = None

        # Posiciones del tablero (coordenadas cartesianas)
        self.board_positions = {
            (0, 0): (75, 75, 0), (0, 1): (150, 75, 0), (0, 2): (225, 75, 0),
            (1, 0): (75, 150, 0), (1, 1): (150, 150, 0), (1, 2): (225, 150, 0),
            (2, 0): (75, 225, 0), (2, 1): (150, 225, 0), (2, 2): (225, 225, 0)
        }

        # Posición de home
        self.home_position = np.array([150, 150, 100])

        # Inicializar cinemática directa
        self.forward_kinematics()

    def forward_kinematics(self, q=None):
        """Cinemática directa: de coordenadas articulares a cartesianas"""
        if q is None:
            q = self.current_q

        q1, q2, q3 = q

        # Para SCARA RPR:
        x = self.L1 * np.cos(q1) + self.L2 * np.cos(q1 + q3)
        y = self.L1 * np.sin(q1) + self.L2 * np.sin(q1 + q3)
        z = self.base_height - q2  # q2 controla la altura

        return np.array([x, y, z])

    def inverse_kinematics(self, x, y, z):
        """Cinemática inversa: de coordenadas cartesianas a articulares"""
        # Calcular q1 (ángulo base)
        q1 = math.atan2(y, x)

        # Calcular distancia al punto en plano XY
        distance_xy = math.sqrt(x ** 2 + y ** 2)

        # Verificar alcanzabilidad
        if distance_xy > (self.L1 + self.L2) or distance_xy < abs(self.L1 - self.L2):
            # Ajustar al punto más cercano alcanzable
            if distance_xy > (self.L1 + self.L2):
                scale = (self.L1 + self.L2) / distance_xy
                x, y = x * scale, y * scale
            else:
                scale = abs(self.L1 - self.L2) / distance_xy
                x, y = x * scale, y * scale
            distance_xy = math.sqrt(x ** 2 + y ** 2)

        # Calcular q3 usando ley de cosenos
        cos_q3 = (distance_xy ** 2 - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        cos_q3 = np.clip(cos_q3, -1, 1)
        q3 = math.acos(cos_q3)

        # q2 es la coordenada z (convertida a desplazamiento prismático)
        q2 = self.base_height - z

        return np.array([q1, q2, q3])

    def cubic_interpolation(self, start_pos, end_pos, num_points=30):
        """Interpolación cúbica para movimiento suave entre dos puntos"""
        trajectory = []

        for i in range(num_points + 1):
            t = i / num_points

            # Polinomio cúbico con velocidades inicial y final cero
            h00 = 2 * t ** 3 - 3 * t ** 2 + 1
            h01 = -2 * t ** 3 + 3 * t ** 2

            # Interpolar cada coordenada
            x = h00 * start_pos[0] + h01 * end_pos[0]
            y = h00 * start_pos[1] + h01 * end_pos[1]
            z = h00 * start_pos[2] + h01 * end_pos[2]

            trajectory.append(np.array([x, y, z]))

        return trajectory

    def check_limits(self, q):
        """Verificar que las coordenadas articulares estén dentro de los límites"""
        for i in range(3):
            if q[i] < self.q_limits['min'][i] or q[i] > self.q_limits['max'][i]:
                return False, f"Articulación {i + 1} fuera de límites: {q[i]:.3f}"
        return True, "OK"

    def start_animation(self, target_pos, callback=None):
        """Iniciar animación hacia una posición objetivo"""
        if self.is_animating:
            return False

        print(f"🎬 Iniciando animación hacia: ({target_pos[0]:.1f}, {target_pos[1]:.1f}, {target_pos[2]:.1f})")

        self.animation_trajectory = self.cubic_interpolation(self.current_pos, target_pos, 25)
        self.animation_index = 0
        self.is_animating = True
        self.animation_callback = callback

        return True

    def update_animation(self):
        """Actualizar un frame de la animación (debe llamarse en el hilo principal)"""
        if not self.is_animating or self.animation_index >= len(self.animation_trajectory):
            return False

        # Obtener punto actual de la animación
        point = self.animation_trajectory[self.animation_index]

        try:
            # Calcular coordenadas articulares
            q_target = self.inverse_kinematics(point[0], point[1], point[2])
            valid, message = self.check_limits(q_target)

            if not valid:
                q_target = np.clip(q_target, self.q_limits['min'], self.q_limits['max'])

            # Actualizar estado del robot
            self.current_q = q_target
            self.current_pos = point
            self.trajectory_history.append(point.copy())

            self.animation_index += 1

            # Verificar si la animación ha terminado
            if self.animation_index >= len(self.animation_trajectory):
                self.is_animating = False
                if self.animation_callback:
                    self.animation_callback(True)
                return False

            return True

        except Exception as e:
            print(f"Error en animación: {e}")
            self.is_animating = False
            if self.animation_callback:
                self.animation_callback(False)
            return False

    def move_to_position_animated(self, target_pos, callback=None):
        """Mover a posición con animación"""
        return self.start_animation(target_pos, callback)

    def place_marker_animated(self, row, col, player, callback=None):
        """Simular colocación de marca con animación completa"""
        if (row, col) not in self.board_positions:
            print("  Error: Posición inválida del tablero")
            if callback:
                callback(False)
            return False

        board_pos = np.array(self.board_positions[(row, col)])

        print(f"  🎬 Animando colocación de {'X' if player == Player.HUMAN else 'O'} en ({row}, {col})")

        # Secuencia de movimientos
        movements = [
            (board_pos[0], board_pos[1], board_pos[2] + 40),  # Aproximación
            (board_pos[0], board_pos[1], board_pos[2] + 10),  # Acercamiento
            (board_pos[0], board_pos[1], board_pos[2]),  # Contacto
            (board_pos[0], board_pos[1], board_pos[2] + 40),  # Retirada
            self.home_position  # Volver a home
        ]

        self.current_movement_sequence = movements
        self.current_movement_index = 0
        self.final_callback = callback
        self.marker_to_place = (row, col, player, board_pos)

        # Iniciar primer movimiento de la secuencia
        self.execute_next_movement()

        return True

    def execute_next_movement(self):
        """Ejecutar siguiente movimiento en la secuencia"""
        if self.current_movement_index < len(self.current_movement_sequence):
            target_pos = self.current_movement_sequence[self.current_movement_index]
            self.move_to_position_animated(target_pos, self.on_movement_complete)
        else:
            # Secuencia completa, colocar marcador
            row, col, player, board_pos = self.marker_to_place
            self.marker_history.append({
                'position': board_pos,
                'player': player,
                'grid_pos': (row, col)
            })
            print(f"  ✅ Marca colocada exitosamente en ({row}, {col})")
            if self.final_callback:
                self.final_callback(True)

    def on_movement_complete(self, success):
        """Callback cuando termina un movimiento individual"""
        if success:
            self.current_movement_index += 1
            self.execute_next_movement()
        else:
            print("  ❌ Error en movimiento")
            if self.final_callback:
                self.final_callback(False)

    def setup_visualization(self):
        """Configurar la visualización por primera vez"""
        if self.fig is None:
            plt.ion()  # Modo interactivo
            self.fig = plt.figure(figsize=(15, 10))
            self.ax = self.fig.add_subplot(111, projection='3d')

    def visualize_robot(self):
        """Visualizar el estado actual del robot"""
        self.setup_visualization()
        self.ax.clear()

        # Calcular puntos de los eslabones
        q1, q2, q3 = self.current_q

        # Puntos de las articulaciones
        joint1 = np.array([0, 0, self.base_height])
        joint2 = np.array([
            self.L1 * np.cos(q1),
            self.L1 * np.sin(q1),
            self.base_height - q2
        ])
        end_effector = self.current_pos

        # Dibujar eslabones
        self.ax.plot([joint1[0], joint2[0]], [joint1[1], joint2[1]], [joint1[2], joint2[2]],
                     'b-', linewidth=4, label='Eslabón 1')
        self.ax.plot([joint2[0], end_effector[0]], [joint2[1], end_effector[1]],
                     [joint2[2], end_effector[2]], 'g-', linewidth=4, label='Eslabón 2')

        # Dibujar articulaciones
        self.ax.scatter(*joint1, c='red', s=150, marker='s', label='Base')
        self.ax.scatter(*joint2, c='orange', s=120, marker='o', label='Articulación 2')

        # Efector final con color diferente si está animando
        effector_color = 'purple' if not self.is_animating else 'magenta'
        self.ax.scatter(*end_effector, c=effector_color, s=100, marker='D',
                        label='Efector Final' + (' (MOVIÉNDOSE)' if self.is_animating else ''))

        # Dibujar trayectoria histórica (solo últimos puntos)
        if len(self.trajectory_history) > 1:
            recent_trajectory = self.trajectory_history[-100:]  # Últimos 100 puntos
            traj_array = np.array(recent_trajectory)
            self.ax.plot(traj_array[:, 0], traj_array[:, 1], traj_array[:, 2],
                         'r--', alpha=0.4, linewidth=1, label='Trayectoria')

        # Dibujar marcadores colocados
        for marker in self.marker_history:
            color = 'blue' if marker['player'] == Player.HUMAN else 'red'
            marker_type = 'X' if marker['player'] == Player.HUMAN else 'o'
            marker_size = 200 if marker['player'] == Player.HUMAN else 150

            self.ax.scatter(*marker['position'], c=color, s=marker_size,
                            marker=marker_type, edgecolors='black', linewidth=2)

            # Etiquetar posición en grid
            row, col = marker['grid_pos']
            player_char = 'X' if marker['player'] == Player.HUMAN else 'O'
            self.ax.text(marker['position'][0], marker['position'][1], marker['position'][2] + 15,
                         f"{player_char} ({row},{col})", fontsize=9, ha='center',
                         fontweight='bold', color=color)

        # Dibujar tablero
        self.draw_board()

        # Configurar gráfico
        self.ax.set_xlabel('X (mm)', fontweight='bold')
        self.ax.set_ylabel('Y (mm)', fontweight='bold')
        self.ax.set_zlabel('Z (mm)', fontweight='bold')

        # Título dinámico
        status = "ANIMANDO MOVIMIENTO" if self.is_animating else "ESPERANDO JUGADA"
        title = f'🤖 SIMULADOR ROBOT SCARA RPR - {status} 🤖'
        self.ax.set_title(title, fontsize=14, fontweight='bold', pad=20)

        self.ax.legend(loc='upper left', bbox_to_anchor=(0, 1))

        # Establecer límites del gráfico
        self.ax.set_xlim(0, 300)
        self.ax.set_ylim(0, 300)
        self.ax.set_zlim(0, 200)

        # Vista isométrica
        self.ax.view_init(elev=25, azim=45)

        # Cuadrícula
        self.ax.grid(True, alpha=0.3)

        plt.tight_layout()
        plt.draw()
        plt.pause(0.001)  # Pausa mínima para actualización

    def draw_board(self):
        """Dibujar el tablero de gato"""
        # Líneas del tablero
        for i in range(1, 3):
            # Líneas verticales
            self.ax.plot([i * 100, i * 100], [0, 300], [0, 0], 'k-', linewidth=3, alpha=0.8)
            # Líneas horizontales
            self.ax.plot([0, 300], [i * 100, i * 100], [0, 0], 'k-', linewidth=3, alpha=0.8)

        # Marco del tablero
        self.ax.plot([0, 300, 300, 0, 0], [0, 0, 300, 300, 0], [0, 0, 0, 0, 0],
                     'k-', linewidth=4, alpha=0.9)

        # Numerar filas y columnas
        for i in range(3):
            for j in range(3):
                self.ax.text(j * 100 + 50, i * 100 + 50, -5, f"{i},{j}",
                             ha='center', va='center', fontsize=8, alpha=0.7)

    def display_status(self):
        """Mostrar estado actual del robot"""
        status = "🟢 MOVIÉNDOSE" if self.is_animating else "🟡 EN REPOSO"
        print(f"\n{'=' * 50}")
        print(f"ESTADO DEL ROBOT SCARA RPR - {status}")
        print(f"{'=' * 50}")
        print(f"Coordenadas articulares:")
        print(f"  q1 (base): {np.degrees(self.current_q[0]):7.1f}°")
        print(f"  q2 (prismática): {self.current_q[1]:7.1f} mm")
        print(f"  q3 (codo): {np.degrees(self.current_q[2]):7.1f}°")
        print(f"Coordenadas cartesianas:")
        print(f"  X: {self.current_pos[0]:7.1f} mm")
        print(f"  Y: {self.current_pos[1]:7.1f} mm")
        print(f"  Z: {self.current_pos[2]:7.1f} mm")
        print(f"{'=' * 50}")


class MinimaxAI:
    def __init__(self, player):
        self.player = player
        self.opponent = Player.HUMAN if player == Player.ROBOT else Player.ROBOT

    def get_best_move(self, game):
        """Obtener mejor movimiento usando Minimax"""
        best_score = float('-inf')
        best_move = None

        for move in game.get_available_moves():
            i, j = move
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
            for move in game.get_available_moves():
                i, j = move
                game.board[i][j] = self.player
                score = self.minimax(game, depth + 1, False)
                game.board[i][j] = Player.EMPTY
                best_score = max(score, best_score)
            return best_score
        else:
            best_score = float('inf')
            for move in game.get_available_moves():
                i, j = move
                game.board[i][j] = self.opponent
                score = self.minimax(game, depth + 1, True)
                game.board[i][j] = Player.EMPTY
                best_score = min(score, best_score)
            return best_score


class SimulationController:
    def __init__(self):
        self.robot = SCARASimulator()
        self.game = TicTacToe()
        self.ai = MinimaxAI(Player.ROBOT)
        self.last_animation_time = 0
        self.animation_frame_delay = 0.05  # 50ms entre frames

    def setup(self):
        """Configuración inicial de la simulación"""
        print("🎮 SIMULADOR ROBOT SCARA RPR - JUEGO DEL GATO 🎮")
        print("🤖 El robot usa algoritmo Minimax - ¡No podrás ganarle!")
        print("🎬 Ahora con ANIMACIÓN EN TIEMPO REAL!")
        print("\n" + "═" * 60)

        # Configurar visualización
        self.robot.setup_visualization()
        self.robot.visualize_robot()

        print("\n📋 CONTROLES:")
        print("  [fila,columna] - Jugar en esa posición (ej: 0,1)")
        print("  status         - Mostrar estado del robot")
        print("  visualizar     - Actualizar visualización")
        print("  reiniciar      - Comenzar nuevo juego")
        print("  quit           - Salir")
        print("═" * 60)

    def run(self):
        """Bucle principal de la simulación"""
        self.setup()

        while True:
            # Actualizar animación si está en curso
            current_time = time.time()
            if (self.robot.is_animating and
                    current_time - self.last_animation_time > self.animation_frame_delay):

                if self.robot.update_animation():
                    self.robot.visualize_robot()
                    self.last_animation_time = current_time
                else:
                    # Animación terminada
                    self.robot.visualize_robot()

            # Procesar entrada del usuario si no hay animación en curso
            if not self.robot.is_animating:
                self.game.display_board()

                if self.game.game_over:
                    choice = input("\n¿Nuevo juego? (s/n): ").strip().lower()
                    if choice == 's':
                        self.game.reset_game()
                        self.robot.marker_history.clear()
                        self.robot.trajectory_history.clear()
                        self.robot.visualize_robot()
                        print("\n🔄 ¡Nuevo juego iniciado!")
                        continue
                    else:
                        break

                if self.game.current_player == Player.HUMAN:
                    # Usar non-blocking input
                    try:
                        user_input = input("\n🎯 Tu movimiento (fila,columna): ").strip().lower()

                        if user_input == 'quit':
                            break
                        elif user_input == 'status':
                            self.robot.display_status()
                            continue
                        elif user_input == 'visualizar':
                            self.robot.visualize_robot()
                            continue
                        elif user_input == 'reiniciar':
                            self.game.reset_game()
                            self.robot.marker_history.clear()
                            self.robot.trajectory_history.clear()
                            self.robot.visualize_robot()
                            print("\n🔄 ¡Nuevo juego iniciado!")
                            continue

                        # Procesar movimiento
                        coords = user_input.split(',')
                        if len(coords) == 2:
                            row, col = int(coords[0]), int(coords[1])

                            if 0 <= row <= 2 and 0 <= col <= 2:
                                if self.game.make_move(row, col, Player.HUMAN):
                                    print(f"\n✅ Colocando X en ({row}, {col})...")

                                    # Ejecutar animación del movimiento humano
                                    self.robot.place_marker_animated(
                                        row, col, Player.HUMAN,
                                        lambda success: self.on_animation_complete(success, "human")
                                    )

                                else:
                                    print("❌ Casilla ocupada. Intenta otra posición.")
                            else:
                                print("❌ Coordenadas deben estar entre 0 y 2.")
                        else:
                            print("❌ Formato incorrecto. Usa: fila,columna (ej: 1,2)")

                    except (ValueError, IndexError):
                        print("❌ Entrada inválida. Usa: fila,columna (ej: 0,1)")
                    except KeyboardInterrupt:
                        break

                elif self.game.current_player == Player.ROBOT and not self.game.game_over:
                    if not self.robot.is_animating:
                        self.robot_turn()

            # Pequeña pausa para no saturar la CPU
            time.sleep(0.01)

        print("\n¡Gracias por jugar! 👋")
        plt.close('all')

    def on_animation_complete(self, success, player_type):
        """Callback cuando termina una animación"""
        if success:
            if player_type == "human" and not self.game.game_over:
                # Después del movimiento humano, es turno del robot
                print("\n🤖 Turno del robot...")
                time.sleep(1)  # Pausa antes de que el robot juegue

    def robot_turn(self):
        """Turno del robot con animación"""
        if self.game.game_over or self.robot.is_animating:
            return

        print("🤖 Robot pensando...", end="")

        # Simular "pensamiento" del robot
        for i in range(3):
            time.sleep(0.3)
            print("💭", end="")
        print()

        move = self.ai.get_best_move(self.game)

        if move:
            row, col = move
            if self.game.make_move(row, col, Player.ROBOT):
                print(f"✅ Robot coloca O en ({row}, {col})")

                # Ejecutar animación del movimiento del robot
                self.robot.place_marker_animated(
                    row, col, Player.ROBOT,
                    lambda success: self.on_animation_complete(success, "robot")
                )
            else:
                print("❌ Error: El robot intentó mover en casilla ocupada")


def main():
    """Función principal"""
    try:
        controller = SimulationController()
        controller.run()
    except KeyboardInterrupt:
        print("\n\n🛑 Simulación terminada por el usuario.")
    except Exception as e:
        print(f"\n❌ Error en la simulación: {e}")
        import traceback
        traceback.print_exc()
    finally:
        plt.close('all')


if __name__ == "__main__":
    main()