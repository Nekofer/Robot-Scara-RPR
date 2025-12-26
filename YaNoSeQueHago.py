import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import tkinter as tk
from tkinter import ttk, messagebox
import math
import time
import random


class SCARARobot:
    def __init__(self):
        # Parámetros del robot SCARA RPR (en metros)
        self.L1 = 0.35  # Longitud del primer brazo
        self.L2 = 0.30  # Longitud del segundo brazo
        self.d3_max = 0.2  # Rango máximo del eje Z

        # Estado actual del robot [q1, q2, d3, q4]
        self.joint_angles = [0.0, 0.0, 0.1, 0.0]

        # Para animación
        self.trajectory = []
        self.current_step = 0
        self.is_moving = False

    def forward_kinematics(self, joint_angles=None):
        """Cinemática directa del robot SCARA RPR"""
        if joint_angles is None:
            joint_angles = self.joint_angles

        q1, q2, d3, q4 = joint_angles

        # Limitar d3 al rango físico
        d3 = max(0.0, min(d3, self.d3_max))

        # Posición en el plano XY
        x = self.L1 * np.cos(q1) + self.L2 * np.cos(q1 + q2)
        y = self.L1 * np.sin(q1) + self.L2 * np.sin(q1 + q2)
        z = d3

        return [x, y, z]

    def inverse_kinematics(self, x, y, z):
        """Cinemática inversa del robot SCARA RPR"""
        # Calcular distancia al origen
        r = np.sqrt(x ** 2 + y ** 2)

        # Verificar si el punto está alcanzable
        if r > (self.L1 + self.L2) or r < abs(self.L1 - self.L2):
            print(f"Punto ({x:.3f}, {y:.3f}) fuera de alcance. r={r:.3f}")
            return None

        # Calcular q2 usando ley de cosenos
        cos_q2 = (x ** 2 + y ** 2 - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        cos_q2 = np.clip(cos_q2, -1.0, 1.0)
        q2 = np.arccos(cos_q2)

        # Usar configuración "codo abajo" (q2 negativo)
        q2 = -q2

        # Calcular q1
        beta = np.arctan2(y, x)
        phi = np.arctan2(self.L2 * np.sin(q2), self.L1 + self.L2 * np.cos(q2))
        q1 = beta - phi

        # d3 es directamente la coordenada Z
        d3 = max(0.0, min(z, self.d3_max))

        # q4 para orientación (0 por defecto)
        q4 = 0.0

        return [q1, q2, d3, q4]

    def cubic_interpolation(self, start_angles, target_angles, num_points=30):
        """Interpolación cúbica para movimiento suave"""
        trajectory = []

        for i in range(num_points):
            t = i / (num_points - 1)
            # Suavizado cúbico
            t_smooth = 3 * t ** 2 - 2 * t ** 3

            interpolated = []
            for j in range(len(start_angles)):
                value = start_angles[j] + (target_angles[j] - start_angles[j]) * t_smooth
                interpolated.append(value)

            trajectory.append(interpolated)

        return trajectory

    def move_to_position(self, target_pos):
        """Preparar movimiento a posición objetivo"""
        print(f"Movimiento solicitado a: {target_pos}")
        target_angles = self.inverse_kinematics(*target_pos)
        if target_angles is None:
            print("Error: Posición no alcanzable")
            return False

        print(f"Ángulos objetivo: {[f'{a:.3f}' for a in target_angles]}")

        self.trajectory = self.cubic_interpolation(self.joint_angles, target_angles)
        self.current_step = 0
        self.is_moving = True
        return True

    def update_movement(self):
        """Actualizar un paso del movimiento"""
        if self.is_moving and self.current_step < len(self.trajectory):
            self.joint_angles = self.trajectory[self.current_step]
            self.current_step += 1
            return True
        else:
            if self.is_moving:
                print("Movimiento completado")
            self.is_moving = False
            return False

    def draw_robot(self, ax):
        """Dibujar el robot en 3D"""
        ax.clear()

        # Calcular posiciones de las articulaciones
        positions = []
        current_pos = np.array([0.0, 0.0, 0.0])
        positions.append(current_pos.copy())

        q1, q2, d3, q4 = self.joint_angles

        # Primer eslabón (Base a Hombro)
        pos1 = current_pos + np.array([
            self.L1 * np.cos(q1),
            self.L1 * np.sin(q1),
            0.0
        ])
        positions.append(pos1.copy())

        # Segundo eslabón (Hombro a Codo)
        pos2 = pos1 + np.array([
            self.L2 * np.cos(q1 + q2),
            self.L2 * np.sin(q1 + q2),
            0.0
        ])
        positions.append(pos2.copy())

        # Eslabón vertical (Prismático - Codo a Efector)
        pos3 = pos2 + np.array([0.0, 0.0, -d3])
        positions.append(pos3.copy())

        # Dibujar eslabones
        colors = ['red', 'blue', 'green', 'purple']
        labels = ['Base', 'Brazo 1', 'Brazo 2', 'Eje Z']

        for i in range(len(positions) - 1):
            start = positions[i]
            end = positions[i + 1]
            ax.plot([start[0], end[0]], [start[1], end[1]], [start[2], end[2]],
                    color=colors[i], linewidth=5, label=labels[i] if i == 0 else "")

            # Dibujar articulaciones
            marker_size = 120 if i < 2 else 80
            ax.scatter(*start, color=colors[i], s=marker_size, alpha=0.8)

        # Efector final
        ax.scatter(*positions[-1], color='black', s=150, marker='D', label='Efector')

        # Configurar vista
        max_reach = self.L1 + self.L2 + 0.1
        ax.set_xlim([-max_reach, max_reach])
        ax.set_ylim([-max_reach, max_reach])
        ax.set_zlim([0, self.d3_max + 0.1])
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_zlabel('Z (m)')
        ax.set_title('Robot SCARA RPR - Juego del Gato')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.view_init(elev=25, azim=45)


class TicTacToe:
    def __init__(self):
        self.board = [[' ' for _ in range(3)] for _ in range(3)]
        self.game_over = False
        self.winner = None

        # Posiciones del tablero (coordenadas cartesianas)
        self.cell_positions = {}
        board_center = [0.3, 0.0, 0.05]  # Centro del tablero
        cell_size = 0.08  # Tamaño de cada celda

        for i in range(3):
            for j in range(3):
                x = board_center[0] + (j - 1) * cell_size
                y = board_center[1] + (1 - i) * cell_size
                self.cell_positions[(i, j)] = [x, y, board_center[2]]

    def make_human_move(self, row, col):
        """Realizar movimiento del humano"""
        if self.game_over or self.board[row][col] != ' ':
            return False

        self.board[row][col] = 'X'  # Humano siempre es X

        # Verificar si el humano ganó
        if self.check_winner('X'):
            self.game_over = True
            self.winner = 'X'
            return True

        # Verificar empate
        if self.is_full():
            self.game_over = True
            self.winner = 'Empate'
            return True

        return True

    def make_robot_move(self, row, col):
        """Realizar movimiento del robot"""
        if self.game_over or self.board[row][col] != ' ':
            return False

        self.board[row][col] = 'O'  # Robot siempre es O

        # Verificar si el robot ganó
        if self.check_winner('O'):
            self.game_over = True
            self.winner = 'O'
            return True

        # Verificar empate
        if self.is_full():
            self.game_over = True
            self.winner = 'Empate'
            return True

        return True

    def check_winner(self, player):
        """Verificar si un jugador ganó"""
        # Filas
        for i in range(3):
            if all(self.board[i][j] == player for j in range(3)):
                return True

        # Columnas
        for j in range(3):
            if all(self.board[i][j] == player for i in range(3)):
                return True

        # Diagonales
        if all(self.board[i][i] == player for i in range(3)):
            return True
        if all(self.board[i][2 - i] == player for i in range(3)):
            return True

        return False

    def is_full(self):
        """Verificar si el tablero está lleno"""
        for row in self.board:
            for cell in row:
                if cell == ' ':
                    return False
        return True

    def reset(self):
        """Reiniciar juego"""
        self.board = [[' ' for _ in range(3)] for _ in range(3)]
        self.game_over = False
        self.winner = None

    def get_robot_move(self):
        """Obtener movimiento inteligente para el robot"""
        empty_cells = [(i, j) for i in range(3) for j in range(3) if self.board[i][j] == ' ']

        if not empty_cells:
            return None

        # Estrategia del robot:
        # 1. Buscar movimiento ganador
        for i, j in empty_cells:
            if self.would_win('O', i, j):
                return (i, j)

        # 2. Bloquear al humano
        for i, j in empty_cells:
            if self.would_win('X', i, j):
                return (i, j)

        # 3. Tomar el centro
        if (1, 1) in empty_cells:
            return (1, 1)

        # 4. Tomar esquinas
        corners = [(0, 0), (0, 2), (2, 0), (2, 2)]
        available_corners = [c for c in corners if c in empty_cells]
        if available_corners:
            return random.choice(available_corners)

        # 5. Cualquier movimiento disponible
        return random.choice(empty_cells)

    def would_win(self, player, row, col):
        """Verificar si un movimiento haría ganar al jugador"""
        # Guardar estado actual
        original = self.board[row][col]
        self.board[row][col] = player

        # Verificar si gana
        wins = self.check_winner(player)

        # Restaurar estado
        self.board[row][col] = original

        return wins


class RobotTicTacToeApp:
    def __init__(self):
        self.robot = SCARARobot()
        self.game = TicTacToe()

        # Crear ventana principal
        self.root = tk.Tk()
        self.root.title("Robot SCARA vs Humano - Juego del Gato")
        self.root.geometry("1100x750")

        # Configurar interfaz
        self.setup_ui()

        # Iniciar loop de animación
        self.animation_loop()

    def setup_ui(self):
        """Configurar interfaz de usuario"""
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # Panel izquierdo - Controles
        left_frame = ttk.Frame(main_frame, width=300)
        left_frame.pack(side=tk.LEFT, fill=tk.Y)
        left_frame.pack_propagate(False)

        # Panel derecho - Visualización
        right_frame = ttk.Frame(main_frame)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # ===== JUEGO DEL GATO =====
        game_frame = ttk.LabelFrame(left_frame, text="Juego del Gato - Humano (X) vs Robot (O)", padding=10)
        game_frame.pack(fill=tk.X, pady=5)

        # Tablero de juego
        self.buttons = []
        for i in range(3):
            row_frame = ttk.Frame(game_frame)
            row_frame.pack()
            btn_row = []
            for j in range(3):
                btn = tk.Button(row_frame, text=" ", font=('Arial', 20, 'bold'),
                                width=3, height=1, bg='white',
                                command=lambda r=i, c=j: self.human_move(r, c))
                btn.pack(side=tk.LEFT, padx=2, pady=2)
                btn_row.append(btn)
            self.buttons.append(btn_row)

        # Estado del juego
        self.status_var = tk.StringVar(value="Tu turno: Coloca tu X")
        self.status_label = ttk.Label(game_frame, textvariable=self.status_var,
                                      font=('Arial', 12, 'bold'), foreground='darkgreen')
        self.status_label.pack(pady=10)

        # Controles
        btn_frame = ttk.Frame(game_frame)
        btn_frame.pack(fill=tk.X, pady=5)

        ttk.Button(btn_frame, text="🔄 Nuevo Juego",
                   command=self.new_game).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        # ===== CONTROL ROBOT =====
        control_frame = ttk.LabelFrame(left_frame, text="Control del Robot SCARA", padding=10)
        control_frame.pack(fill=tk.X, pady=5)

        # Posición actual
        pos_info = ttk.Label(control_frame, text="Posición del efector:",
                             font=('Arial', 10, 'bold'))
        pos_info.pack(anchor=tk.W)

        self.pos_var = tk.StringVar(value="X: 0.300 m, Y: 0.000 m, Z: 0.100 m")
        pos_label = ttk.Label(control_frame, textvariable=self.pos_var,
                              font=('Consolas', 9), background='lightyellow')
        pos_label.pack(anchor=tk.W, fill=tk.X, pady=2)

        # Estado del robot
        self.robot_status_var = tk.StringVar(value="🤖 Robot: Esperando")
        robot_status = ttk.Label(control_frame, textvariable=self.robot_status_var,
                                 font=('Arial', 10))
        robot_status.pack(anchor=tk.W, pady=5)

        # ===== INFORMACIÓN =====
        info_frame = ttk.LabelFrame(left_frame, text="Instrucciones", padding=10)
        info_frame.pack(fill=tk.BOTH, expand=True)

        info_text = """🎮 CÓMO JUGAR:

1. TÚ eres las ❌ (X)
2. El ROBOT es las ⭕ (O)
3. Haz clic en una casilla vacía para colocar tu X
4. El robot moverá automáticamente su brazo para colocar su O

🤖 CARACTERÍSTICAS DEL ROBOT:
• Robot SCARA RPR (2 rotacionales + 1 prismático)
• Movimiento con interpolación cúbica suave
• Área de trabajo: Radio 65 cm, Altura 20 cm

🎯 ESTRATEGIA DEL ROBOT:
• Intenta ganar si puede
• Bloquea tus jugadas ganadoras
• Prioriza el centro y esquinas"""

        info_label = ttk.Label(info_frame, text=info_text, justify=tk.LEFT,
                               font=('Arial', 9))
        info_label.pack(anchor=tk.W, fill=tk.BOTH, expand=True)

        # ===== VISUALIZACIÓN 3D =====
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

        self.fig = plt.figure(figsize=(8, 6), dpi=100)
        self.ax = self.fig.add_subplot(111, projection='3d')

        self.canvas = FigureCanvasTkAgg(self.fig, right_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Dibujar tablero inicial
        self.draw_game_board()

    def draw_game_board(self):
        """Dibujar tablero de juego en 3D"""
        board_size = 0.25
        center = [0.3, 0.0, 0.0]

        # Base del tablero (madera)
        x = [center[0] - board_size / 2, center[0] + board_size / 2,
             center[0] + board_size / 2, center[0] - board_size / 2]
        y = [center[1] - board_size / 2, center[1] - board_size / 2,
             center[1] + board_size / 2, center[1] + board_size / 2]
        self.ax.plot_trisurf(x + [x[0]], y + [y[0]], [0, 0, 0, 0, 0],
                             color='sandybrown', alpha=0.9)

        # Líneas del tablero
        cell_size = board_size / 3
        for i in range(1, 3):
            # Líneas verticales
            x_line = center[0] - board_size / 2 + i * cell_size
            self.ax.plot([x_line, x_line],
                         [center[1] - board_size / 2, center[1] + board_size / 2],
                         [0.01, 0.01], 'k-', linewidth=3, alpha=0.8)
            # Líneas horizontales
            y_line = center[1] - board_size / 2 + i * cell_size
            self.ax.plot([center[0] - board_size / 2, center[0] + board_size / 2],
                         [y_line, y_line],
                         [0.01, 0.01], 'k-', linewidth=3, alpha=0.8)

    def update_display(self):
        """Actualizar visualización completa"""
        # Dibujar robot
        self.robot.draw_robot(self.ax)

        # Dibujar marcas del juego en el tablero 3D
        for (i, j), pos in self.game.cell_positions.items():
            if self.game.board[i][j] == 'X':
                # Dibujar X roja (Humano)
                size = 0.018
                self.ax.plot([pos[0] - size, pos[0] + size],
                             [pos[1] - size, pos[1] + size],
                             [pos[2] + 0.015, pos[2] + 0.015], 'red', linewidth=4)
                self.ax.plot([pos[0] - size, pos[0] + size],
                             [pos[1] + size, pos[1] - size],
                             [pos[2] + 0.015, pos[2] + 0.015], 'red', linewidth=4)
            elif self.game.board[i][j] == 'O':
                # Dibujar O azul (Robot)
                theta = np.linspace(0, 2 * np.pi, 25)
                radius = 0.018
                x_c = pos[0] + radius * np.cos(theta)
                y_c = pos[1] + radius * np.sin(theta)
                self.ax.plot(x_c, y_c, np.full_like(x_c, pos[2] + 0.015),
                             'blue', linewidth=4)

        # Actualizar canvas
        self.canvas.draw()

        # Actualizar información de posición
        pos = self.robot.forward_kinematics()
        self.pos_var.set(f"X: {pos[0]:.3f} m, Y: {pos[1]:.3f} m, Z: {pos[2]:.3f} m")

        # Actualizar estado del juego
        if self.game.game_over:
            if self.game.winner == 'Empate':
                self.status_var.set("¡Empate! 🤝")
                self.status_label.config(foreground='orange')
            elif self.game.winner == 'X':
                self.status_var.set("¡Ganaste! 🎉")
                self.status_label.config(foreground='green')
            else:
                self.status_var.set("¡Gana el Robot! 🤖")
                self.status_label.config(foreground='red')
        else:
            self.status_var.set("Tu turno: Coloca tu ❌")
            self.status_label.config(foreground='darkgreen')

        # Actualizar estado del robot
        if self.robot.is_moving:
            self.robot_status_var.set("🤖 Robot: Moviéndose...")
        else:
            self.robot_status_var.set("🤖 Robot: Esperando")

        # Actualizar botones del tablero
        self.update_buttons()

    def update_buttons(self):
        """Actualizar estado de los botones del tablero"""
        for i in range(3):
            for j in range(3):
                text = self.game.board[i][j]
                self.buttons[i][j].config(text=text)

                # Colores y estados
                if text == 'X':
                    self.buttons[i][j].config(bg='lightcoral', state=tk.DISABLED)
                elif text == 'O':
                    self.buttons[i][j].config(bg='lightblue', state=tk.DISABLED)
                else:
                    if self.game.game_over or self.robot.is_moving:
                        self.buttons[i][j].config(bg='white', state=tk.DISABLED)
                    else:
                        self.buttons[i][j].config(bg='white', state=tk.NORMAL)

    def human_move(self, row, col):
        """Manejar movimiento del humano"""
        if self.robot.is_moving or self.game.game_over or self.game.board[row][col] != ' ':
            return

        print(f"Humano juega en ({row}, {col})")

        # Realizar movimiento del humano
        if self.game.make_human_move(row, col):
            self.update_display()

            # Si el juego no terminó, el robot juega
            if not self.game.game_over:
                self.root.after(1000, self.robot_turn)

    def robot_turn(self):
        """Turno del robot"""
        if self.game.game_over or self.robot.is_moving:
            return

        print("Turno del robot...")

        # Obtener movimiento del robot
        move = self.game.get_robot_move()
        if move:
            row, col = move
            print(f"Robot juega en ({row}, {col})")

            # Realizar movimiento en el juego
            self.game.make_robot_move(row, col)

            # Mover el robot físicamente a esa posición
            self.move_robot_to_cell(row, col)

    def move_robot_to_cell(self, row, col):
        """Mover el robot a una celda específica"""
        target_pos = self.game.cell_positions[(row, col)].copy()
        target_pos[2] += 0.02  # Pequeño offset para no tocar el tablero

        if self.robot.move_to_position(target_pos):
            print(f"Robot moviéndose a celda ({row}, {col})")
        else:
            print(f"Error: No se pudo mover a celda ({row}, {col})")

    def new_game(self):
        """Iniciar nuevo juego"""
        print("Iniciando nuevo juego...")
        self.game.reset()
        # Mover robot a posición central de descanso
        self.robot.move_to_position([0.3, 0.0, 0.12])
        self.update_display()

    def animation_loop(self):
        """Loop principal de animación"""
        if self.robot.is_moving:
            if self.robot.update_movement():
                # Animación en progreso
                self.update_display()
                self.root.after(30, self.animation_loop)  # ~33 FPS
            else:
                # Animación completada
                self.update_display()
                self.root.after(100, self.animation_loop)
        else:
            # Sin animación activa
            self.root.after(100, self.animation_loop)

    def run(self):
        """Ejecutar aplicación"""
        try:
            # Iniciar en posición central
            self.new_game()
            self.root.mainloop()
        except Exception as e:
            print(f"Error: {e}")
            import traceback
            traceback.print_exc()


# Ejecutar aplicación
if __name__ == "__main__":
    print("Iniciando Robot SCARA vs Humano - Juego del Gato...")
    app = RobotTicTacToeApp()
    app.run()