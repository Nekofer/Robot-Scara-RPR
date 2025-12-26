import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import tkinter as tk
from tkinter import filedialog, ttk, messagebox
import math
import time
from enum import Enum
import os
import json


class JointType(Enum):
    REVOLUTE = 1
    PRISMATIC = 2
    FIXED = 3


class Link:
    def __init__(self, name, length, mass, com, color=None):
        self.name = name
        self.length = float(length)
        self.mass = float(mass)
        self.com = np.array(com, dtype=float)
        self.color = color if color is not None else np.array([0.5, 0.5, 0.5], dtype=float)
        self.joint_type = JointType.REVOLUTE
        self.joint_axis = np.array([0, 0, 1], dtype=float)

    def set_joint(self, joint_type, axis=None):
        self.joint_type = joint_type
        if axis is not None:
            self.joint_axis = np.array(axis, dtype=float)


class RobotSimulator:
    def __init__(self):
        self.links = []
        self.joint_angles = []
        self.base_position = np.array([0.0, 0.0, 0.0], dtype=float)
        self.fig = None
        self.ax = None
        self.canvas = None

        # Configuración de visualización
        self.show_simplified = True
        self.show_collision = True
        self.animation_speed = 1.0
        self.trajectory_points = []
        self.animation_running = False

    def add_link(self, link):
        self.links.append(link)
        self.joint_angles.append(0.0)

    def create_scara_robot(self):
        """Crear robot SCARA RPR realista con parámetros físicos típicos"""
        print("Creando robot SCARA RPR realista...")
        self.links.clear()
        self.joint_angles.clear()

        # Parámetros típicos de un robot SCARA RPR (en metros)

        # Base fija
        base = Link("Base", 0.15, 8.0, [0.0, 0.0, 0.075])
        base.set_joint(JointType.FIXED)
        base.color = np.array([0.3, 0.3, 0.3], dtype=float)
        self.add_link(base)

        # Primer eslabón revoluto (hombro)
        link1_length = 0.35  # 350mm típico para SCARA
        shoulder = Link("Brazo1", link1_length, 4.5, [link1_length / 2, 0.0, 0.0])
        shoulder.set_joint(JointType.REVOLUTE, [0.0, 0.0, 1.0])
        shoulder.color = np.array([0.8, 0.2, 0.2], dtype=float)
        self.add_link(shoulder)

        # Segundo eslabón revoluto (codo)
        link2_length = 0.30  # 300mm
        elbow = Link("Brazo2", link2_length, 3.0, [link2_length / 2, 0.0, 0.0])
        elbow.set_joint(JointType.REVOLUTE, [0.0, 0.0, 1.0])
        elbow.color = np.array([0.2, 0.6, 0.2], dtype=float)
        self.add_link(elbow)

        # Eslabón prismático (movimiento vertical Z) - CORREGIDO
        # Para prismático, la "longitud" representa la posición inicial
        prismatic = Link("Eje_Z", 0.0, 2.5, [0.0, 0.0, 0.0])  # Longitud 0 porque se mueve
        prismatic.set_joint(JointType.PRISMATIC, [0.0, 0.0, -1.0])  # Eje Z negativo
        prismatic.color = np.array([0.2, 0.2, 0.8], dtype=float)
        self.add_link(prismatic)

        # Efector final (herramienta)
        end_effector = Link("Efector", 0.08, 0.5, [0.0, 0.0, -0.04])
        end_effector.set_joint(JointType.FIXED)
        end_effector.color = np.array([0.9, 0.7, 0.1], dtype=float)
        self.add_link(end_effector)

        # Ángulos iniciales (posición home)
        self.joint_angles = [0.0, 0.0, 0.1, 0.0]  # q1, q2, d3, q4 (efector fijo)

        print(f"Robot SCARA RPR creado con {len(self.links)} eslabones")
        print(f"Longitudes: Brazo1={link1_length}m, Brazo2={link2_length}m")
        print(f"Rango prismático: 0.0 - 0.2 m")
        return True

    def forward_kinematics_scara(self, joint_angles=None):
        """Cinemática directa específica para SCARA RPR"""
        if joint_angles is None:
            joint_angles = self.joint_angles

        if len(joint_angles) < 4:
            joint_angles = joint_angles + [0.0] * (4 - len(joint_angles))

        q1, q2, d3, q4 = joint_angles

        # Parámetros geométricos del SCARA
        L1 = 0.35  # Longitud del primer brazo
        L2 = 0.30  # Longitud del segundo brazo
        d3_max = 0.2  # Rango máximo del eje Z (prismático)

        # Limitar d3 al rango físico
        d3 = max(0.0, min(d3, d3_max))

        # Posición en el plano XY (cinemática SCARA estándar)
        x = L1 * np.cos(q1) + L2 * np.cos(q1 + q2)
        y = L1 * np.sin(q1) + L2 * np.sin(q1 + q2)
        z = d3  # Posición Z del eje prismático

        # Orientación del efector (q1 + q2 + q4)
        theta = q1 + q2 + q4

        return [x, y, z], theta

    def forward_kinematics(self, joint_angles=None):
        """Calcular cinemática directa completa para visualización - CORREGIDA"""
        if joint_angles is None:
            joint_angles = self.joint_angles

        positions = [self.base_position.copy()]
        current_pos = self.base_position.copy().astype(float)
        current_rot = np.eye(3).astype(float)

        for i, (link, angle) in enumerate(zip(self.links, joint_angles)):
            if link.joint_type == JointType.REVOLUTE:
                # Matriz de rotación para articulación revoluta
                axis = link.joint_axis / np.linalg.norm(link.joint_axis)
                cos_a = np.cos(angle)
                sin_a = np.sin(angle)
                c = 1.0 - cos_a

                R = np.array([
                    [cos_a + axis[0] * axis[0] * c, axis[0] * axis[1] * c - axis[2] * sin_a,
                     axis[0] * axis[2] * c + axis[1] * sin_a],
                    [axis[1] * axis[0] * c + axis[2] * sin_a, cos_a + axis[1] * axis[1] * c,
                     axis[1] * axis[2] * c - axis[0] * sin_a],
                    [axis[2] * axis[0] * c - axis[1] * sin_a, axis[2] * axis[1] * c + axis[0] * sin_a,
                     cos_a + axis[2] * axis[2] * c]
                ], dtype=float)

                current_rot = current_rot @ R

                # Para eslabones revolutos, usar la longitud definida
                displacement = current_rot @ np.array([link.length, 0.0, 0.0], dtype=float)

            elif link.joint_type == JointType.PRISMATIC:
                # CORREGIDO: Para prismático, el desplazamiento es solo en el eje
                # La "longitud" del link es 0, el movimiento viene del ángulo
                displacement = current_rot @ (link.joint_axis * float(angle))

            else:  # FIXED
                displacement = current_rot @ np.array([link.length, 0.0, 0.0], dtype=float)

            current_pos = current_pos.astype(float) + displacement.astype(float)
            positions.append(current_pos.copy())

        return positions

    def inverse_kinematics_scara(self, x, y, z):
        """Cinemática inversa para robot SCARA RPR"""
        L1 = 0.35
        L2 = 0.30
        d3_max = 0.2

        # Calcular q1 y q2 (articulaciones rotacionales)
        D = (x ** 2 + y ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)

        # Verificar alcanzabilidad
        if abs(D) > 1.0:
            print("Punto fuera del alcance del robot")
            return None

        # Dos soluciones posibles (configuración codo arriba/abajo)
        q2_1 = np.arctan2(np.sqrt(1 - D ** 2), D)
        q2_2 = np.arctan2(-np.sqrt(1 - D ** 2), D)

        # Usar configuración codo abajo (más común)
        q2 = q2_2

        q1 = np.arctan2(y, x) - np.arctan2(L2 * np.sin(q2), L1 + L2 * np.cos(q2))

        # d3 es directamente la coordenada Z (limitada)
        d3 = max(0.0, min(z, d3_max))

        # q4 se puede usar para orientación (0 por defecto)
        q4 = 0.0

        return [q1, q2, d3, q4]

    def check_collision(self, positions):
        """Verificar colisiones para SCARA RPR"""
        if not self.show_collision:
            return False

        # Colisión con el suelo
        for pos in positions:
            if pos[2] < 0.0:
                return True

        # Verificar límites de trabajo típicos de SCARA
        end_pos = positions[-1]
        radius = np.sqrt(end_pos[0] ** 2 + end_pos[1] ** 2)

        # Límite de radio máximo (brazos extendidos)
        max_radius = 0.35 + 0.30  # L1 + L2
        if radius > max_radius + 0.05:  # Pequeño margen
            return True

        return False

    def set_joint_angle(self, joint_index, angle):
        """Establecer ángulo/posición de articulación"""
        if 0 <= joint_index < len(self.joint_angles):
            # Para articulación prismática (índice 2), limitar el rango
            if joint_index == 2 and self.links[joint_index].joint_type == JointType.PRISMATIC:
                angle = max(0.0, min(float(angle), 0.2))  # 200mm máximo
            else:
                angle = float(angle)

            self.joint_angles[joint_index] = angle
            return True
        return False

    def set_all_joints(self, angles):
        """Establecer todos los ángulos articulares"""
        if len(angles) == len(self.joint_angles):
            adjusted_angles = []
            for i, angle in enumerate(angles):
                if i == 2 and self.links[i].joint_type == JointType.PRISMATIC:
                    adjusted_angles.append(max(0.0, min(float(angle), 0.2)))
                else:
                    adjusted_angles.append(float(angle))

            self.joint_angles = adjusted_angles
            return True
        return False

    def draw_robot(self, positions):
        """Dibujar el robot SCARA RPR en el gráfico - CORREGIDO"""
        if self.ax is None:
            return

        self.ax.clear()

        # Dibujar eslabones
        for i in range(len(positions) - 1):
            start = positions[i]
            end = positions[i + 1]

            if i < len(self.links):
                color = self.links[i].color

                # Línea del eslabón
                linewidth = 6 if i in [1, 2] else 4  # Brazos principales más gruesos

                # Para el eslabón prismático, dibujar de manera diferente
                if i == 3:  # Eslabón prismático (índice 3)
                    # Dibujar una línea vertical que represente el movimiento prismático
                    self.ax.plot([start[0], end[0]], [start[1], end[1]], [start[2], end[2]],
                                 color=color, linewidth=3, linestyle='-',
                                 label=f'{self.links[i].name}')
                else:
                    self.ax.plot([start[0], end[0]], [start[1], end[1]], [start[2], end[2]],
                                 color=color, linewidth=linewidth,
                                 label=f'{self.links[i].name}' if i == 0 else "")

                # Articulación
                joint_type = self.links[i].joint_type
                if joint_type == JointType.REVOLUTE:
                    marker_color = 'red'
                    marker = 'o'
                    marker_size = 100 if i in [0, 1] else 80
                elif joint_type == JointType.PRISMATIC:
                    marker_color = 'blue'
                    marker = 's'
                    marker_size = 90
                else:
                    marker_color = 'gray'
                    marker = '^'
                    marker_size = 60

                self.ax.scatter(*start, c=marker_color, s=marker_size, marker=marker, alpha=0.8)

                # Etiqueta de articulación
                type_str = "R" if joint_type == JointType.REVOLUTE else "P" if joint_type == JointType.PRISMATIC else "F"
                joint_name = f'J{i + 1}({type_str})'
                if i == 2:  # Articulación prismática
                    joint_name += f'\nd={self.joint_angles[i]:.3f}m'
                self.ax.text(start[0], start[1], start[2] + 0.05,
                             joint_name, fontsize=8, fontweight='bold')

        # Efector final
        if len(positions) > 0:
            end_effector = positions[-1]
            self.ax.scatter(*end_effector, c='green', s=120, marker='D',
                            label='Efector Final', alpha=0.8, edgecolors='black')

            # Sistema de coordenadas del efector final
            axis_length = 0.05
            self.ax.quiver(end_effector[0], end_effector[1], end_effector[2],
                           axis_length, 0.0, 0.0, color='r', linewidth=2, alpha=0.7)
            self.ax.quiver(end_effector[0], end_effector[1], end_effector[2],
                           0.0, axis_length, 0.0, color='g', linewidth=2, alpha=0.7)
            self.ax.quiver(end_effector[0], end_effector[1], end_effector[2],
                           0.0, 0.0, axis_length, color='b', linewidth=2, alpha=0.7)

            # Mostrar coordenadas del efector final
            pos, orient = self.forward_kinematics_scara()
            self.ax.text(0.05, 0.95, 1.4,
                         f'Pos: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) m\n'
                         f'Orient: {np.degrees(orient):.1f}°',
                         transform=self.ax.transAxes, fontsize=9,
                         bbox=dict(boxstyle="round,pad=0.3", facecolor="white", alpha=0.8))

            # Verificar colisiones
            if self.check_collision(positions):
                self.ax.scatter(*end_effector, c='yellow', s=400, marker='*',
                                edgecolors='red', linewidth=3, label='¡COLISIÓN!')

        # Configurar el gráfico
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.set_zlabel('Z (m)')
        self.ax.set_title('Robot SCARA RPR - Simulación Realista', fontweight='bold', fontsize=12)
        self.ax.legend()

        # Límites optimizados para SCARA
        max_reach = 0.35 + 0.30 + 0.1
        self.ax.set_xlim([-max_reach, max_reach])
        self.ax.set_ylim([-max_reach, max_reach])
        self.ax.set_zlim([0.0, 0.4])

        # Dibujar área de trabajo aproximada
        self.draw_workspace()

        self.ax.grid(True, alpha=0.3)
        self.ax.view_init(elev=30, azim=45)

    def draw_workspace(self):
        """Dibujar área de trabajo del SCARA"""
        L1 = 0.35
        L2 = 0.30

        # Área de trabajo en forma de anillo
        theta = np.linspace(0, 2 * np.pi, 50)
        r_inner = abs(L1 - L2)
        r_outer = L1 + L2

        # Dibujar círculos de límites
        x_inner = r_inner * np.cos(theta)
        y_inner = r_inner * np.sin(theta)
        x_outer = r_outer * np.cos(theta)
        y_outer = r_outer * np.sin(theta)

        self.ax.plot(x_inner, y_inner, 0.01, 'r--', alpha=0.5, linewidth=1, label='Límite interno')
        self.ax.plot(x_outer, y_outer, 0.01, 'r--', alpha=0.5, linewidth=1, label='Límite externo')

    def generate_test_trajectory(self, n_points=50):
        """Generar trayectoria de prueba específica para SCARA"""
        trajectory = []

        # Trayectoria circular en XY con movimiento vertical
        for i in range(n_points):
            t = i / n_points * 2.0 * np.pi

            # Movimiento circular en XY
            radius = 0.2  # Radio de la trayectoria
            x = radius * np.cos(t)
            y = radius * np.sin(t)

            # Movimiento sinusoidal en Z
            z = 0.1 + 0.08 * np.sin(2 * t)

            # Cinemática inversa para obtener ángulos articulares
            joint_angles = self.inverse_kinematics_scara(x, y, z)
            if joint_angles is not None:
                trajectory.append(joint_angles)

        return trajectory

    def move_to_point(self, x, y, z):
        """Mover efector a punto cartesiano específico"""
        joint_angles = self.inverse_kinematics_scara(x, y, z)
        if joint_angles is not None:
            self.set_all_joints(joint_angles)
            return True
        return False

    def visualize(self, canvas=None):
        """Visualizar el estado actual del robot"""
        if not self.links:
            print("No hay robot para visualizar")
            return

        positions = self.forward_kinematics()
        self.draw_robot(positions)

        if canvas:
            canvas.draw()
        else:
            plt.draw()
            plt.pause(0.01)


class RobotSimulatorGUI:
    def __init__(self):
        self.simulator = RobotSimulator()
        self.root = tk.Tk()
        self.root.title("Simulador de Robot SCARA RPR - Versión Realista")
        self.root.geometry("1200x800")

        # Manejar cierre de ventana
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)

        self.setup_gui()
        # Crear robot SCARA RPR por defecto
        self.load_preset("scara")

    def on_closing(self):
        """Manejar cierre de la aplicación"""
        self.simulator.animation_running = False
        self.root.quit()
        self.root.destroy()

    def setup_gui(self):
        """Configurar interfaz gráfica"""
        # Frame principal
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # Panel izquierdo - Controles
        left_frame = ttk.Frame(main_frame, width=350)
        left_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        left_frame.pack_propagate(False)

        # Panel derecho - Visualización
        right_frame = ttk.Frame(main_frame)
        right_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # ===== CONTROLES ESPECÍFICOS PARA SCARA RPR =====
        scara_frame = ttk.LabelFrame(left_frame, text="Control SCARA RPR", padding=10)
        scara_frame.pack(fill=tk.X, pady=(0, 10))

        # Control cartesiano
        ttk.Label(scara_frame, text="Posición Cartesiana:", font=('Arial', 10, 'bold')).pack(anchor=tk.W, pady=5)

        coords_frame = ttk.Frame(scara_frame)
        coords_frame.pack(fill=tk.X, pady=5)

        # Coordenada X
        x_frame = ttk.Frame(coords_frame)
        x_frame.pack(fill=tk.X, pady=2)
        ttk.Label(x_frame, text="X:").pack(side=tk.LEFT)
        self.x_var = tk.DoubleVar(value=0.3)
        x_scale = ttk.Scale(x_frame, from_=-0.5, to=0.5, orient=tk.HORIZONTAL,
                            variable=self.x_var)
        x_scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(x_frame, textvariable=self.x_var, width=5).pack(side=tk.RIGHT)

        # Coordenada Y
        y_frame = ttk.Frame(coords_frame)
        y_frame.pack(fill=tk.X, pady=2)
        ttk.Label(y_frame, text="Y:").pack(side=tk.LEFT)
        self.y_var = tk.DoubleVar(value=0.2)
        y_scale = ttk.Scale(y_frame, from_=-0.5, to=0.5, orient=tk.HORIZONTAL,
                            variable=self.y_var)
        y_scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(y_frame, textvariable=self.y_var, width=5).pack(side=tk.RIGHT)

        # Coordenada Z
        z_frame = ttk.Frame(coords_frame)
        z_frame.pack(fill=tk.X, pady=2)
        ttk.Label(z_frame, text="Z:").pack(side=tk.LEFT)
        self.z_var = tk.DoubleVar(value=0.1)
        z_scale = ttk.Scale(z_frame, from_=0.0, to=0.2, orient=tk.HORIZONTAL,
                            variable=self.z_var)
        z_scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(z_frame, textvariable=self.z_var, width=5).pack(side=tk.RIGHT)

        ttk.Button(scara_frame, text="Mover a Posición",
                   command=self.move_to_cartesian).pack(fill=tk.X, pady=5)

        # ===== CONTROL DE ARTICULACIONES =====
        joints_frame = ttk.LabelFrame(left_frame, text="Control de Articulaciones", padding=10)
        joints_frame.pack(fill=tk.X, pady=(0, 10))

        self.joint_vars = []
        self.joint_scales = []

        # Frame para las articulaciones
        joints_container = ttk.Frame(joints_frame)
        joints_container.pack(fill=tk.BOTH, expand=True)

        # Canvas con scrollbar
        canvas = tk.Canvas(joints_container, height=200)
        scrollbar = ttk.Scrollbar(joints_container, orient=tk.VERTICAL, command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)

        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)

        # Crear controles para articulaciones
        joint_names = ["Base (R)", "Hombro (R)", "Eje Z (P)", "Efector (F)"]
        joint_ranges = [(-180, 180), (-180, 180), (0, 0.2), (0, 0)]

        for i in range(4):
            joint_frame = ttk.Frame(scrollable_frame)
            joint_frame.pack(fill=tk.X, pady=3)

            var = tk.DoubleVar(value=0.0)
            self.joint_vars.append(var)

            # Label con nombre de articulación
            label = ttk.Label(joint_frame, text=f"J{i + 1} {joint_names[i]}:", width=12)
            label.pack(side=tk.LEFT)

            # Slider para controlar la articulación
            from_val, to_val = joint_ranges[i]
            scale = ttk.Scale(joint_frame, from_=from_val, to=to_val, orient=tk.HORIZONTAL,
                              variable=var, command=lambda v, idx=i: self.update_joint(idx))
            scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
            self.joint_scales.append(scale)

            # Valor actual
            value_label = ttk.Label(joint_frame, textvariable=var, width=5)
            value_label.pack(side=tk.RIGHT)

            # Botón de reset
            ttk.Button(joint_frame, text="0", width=3,
                       command=lambda idx=i: self.reset_joint(idx)).pack(side=tk.RIGHT, padx=2)

        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # Botones de control global
        control_frame = ttk.Frame(joints_frame)
        control_frame.pack(fill=tk.X, pady=5)
        ttk.Button(control_frame, text="🔄 Reset Todas",
                   command=self.reset_all_joints).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        ttk.Button(control_frame, text="🏠 Posición Home",
                   command=self.go_home).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        # ===== CONFIGURACIÓN =====
        config_frame = ttk.LabelFrame(left_frame, text="Configuración", padding=10)
        config_frame.pack(fill=tk.X, pady=(0, 10))

        self.collision_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(config_frame, text="Detección de Colisiones",
                        variable=self.collision_var,
                        command=self.toggle_collision).pack(anchor=tk.W, pady=2)

        # Velocidad de animación
        speed_frame = ttk.Frame(config_frame)
        speed_frame.pack(fill=tk.X, pady=5)
        ttk.Label(speed_frame, text="Velocidad:").pack(side=tk.LEFT)
        self.speed_var = tk.DoubleVar(value=1.0)
        self.speed_scale = ttk.Scale(speed_frame, from_=0.1, to=3.0, orient=tk.HORIZONTAL,
                                     variable=self.speed_var, command=self.update_speed)
        self.speed_scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(speed_frame, textvariable=self.speed_var, width=3).pack(side=tk.RIGHT)

        # ===== ANIMACIÓN =====
        anim_frame = ttk.LabelFrame(left_frame, text="Animación", padding=10)
        anim_frame.pack(fill=tk.X, pady=(0, 10))

        ttk.Button(anim_frame, text="🎬 Generar Trayectoria",
                   command=self.generate_trajectory).pack(fill=tk.X, pady=2)
        ttk.Button(anim_frame, text="▶️ Ejecutar Animación",
                   command=self.run_animation).pack(fill=tk.X, pady=2)
        ttk.Button(anim_frame, text="⏹️ Detener Animación",
                   command=self.stop_animation).pack(fill=tk.X, pady=2)

        # ===== INFORMACIÓN =====
        info_frame = ttk.LabelFrame(left_frame, text="Información del Robot", padding=10)
        info_frame.pack(fill=tk.BOTH, expand=True)

        self.info_text = tk.Text(info_frame, height=15, width=35, font=('Consolas', 9))
        scrollbar_info = ttk.Scrollbar(info_frame, orient=tk.VERTICAL, command=self.info_text.yview)
        self.info_text.configure(yscrollcommand=scrollbar_info.set)

        self.info_text.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar_info.pack(side=tk.RIGHT, fill=tk.Y)

        # ===== VISUALIZACIÓN 3D =====
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

        # Crear figura de matplotlib
        self.fig = plt.figure(figsize=(8, 6), dpi=100)
        self.ax = self.fig.add_subplot(111, projection='3d')

        # Canvas de matplotlib embebido
        self.canvas = FigureCanvasTkAgg(self.fig, right_frame)

        # Barra de herramientas
        toolbar = NavigationToolbar2Tk(self.canvas, right_frame)
        toolbar.update()

        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Conectar el canvas al simulador
        self.simulator.fig = self.fig
        self.simulator.ax = self.ax
        self.simulator.canvas = self.canvas

        # Botón de actualización
        ttk.Button(right_frame, text="🔄 Actualizar Vista",
                   command=self.update_visualization).pack(pady=5)

    def update_cartesian(self, value=None):
        """Actualizar posición cartesiana desde sliders"""
        pass

    def move_to_cartesian(self):
        """Mover robot a posición cartesiana especificada"""
        x = self.x_var.get()
        y = self.y_var.get()
        z = self.z_var.get()

        success = self.simulator.move_to_point(x, y, z)
        if success:
            self.update_joint_controls()
            self.update_visualization()
        else:
            messagebox.showerror("Error", "Posición fuera del alcance del robot")

    def update_joint_controls(self):
        """Actualizar controles de articulaciones"""
        n_joints = len(self.simulator.joint_angles)

        for i in range(4):
            if i < n_joints:
                self.joint_scales[i].config(state=tk.NORMAL)
                # Convertir a grados para articulaciones rotacionales, metros para prismáticas
                if i == 2:  # Articulación prismática
                    current_val = self.simulator.joint_angles[i]
                else:
                    current_val = np.degrees(self.simulator.joint_angles[i])
                self.joint_vars[i].set(current_val)
            else:
                self.joint_scales[i].config(state=tk.DISABLED)
                self.joint_vars[i].set(0.0)

    def update_joint(self, joint_index):
        """Actualizar articulación desde control"""
        if joint_index < len(self.simulator.joint_angles):
            # Para articulación prismática usar metros, para rotacionales usar radianes
            if joint_index == 2:  # Articulación prismática
                angle = self.joint_vars[joint_index].get()
            else:
                angle_deg = self.joint_vars[joint_index].get()
                angle = np.radians(angle_deg)

            if self.simulator.set_joint_angle(joint_index, angle):
                self.update_visualization()

    def reset_joint(self, joint_index):
        """Resetear articulación a cero"""
        if joint_index < len(self.simulator.joint_angles):
            self.joint_vars[joint_index].set(0.0)
            self.simulator.set_joint_angle(joint_index, 0.0)
            self.update_visualization()

    def reset_all_joints(self):
        """Resetear todas las articulaciones a cero"""
        for i in range(len(self.simulator.joint_angles)):
            self.joint_vars[i].set(0.0)
            self.simulator.set_joint_angle(i, 0.0)
        self.update_visualization()

    def go_home(self):
        """Ir a posición home"""
        home_position = [0.0, 0.0, 0.1, 0.0]  # q1, q2, d3, q4
        self.simulator.set_all_joints(home_position)
        self.update_joint_controls()
        self.update_visualization()

    def toggle_collision(self):
        """Alternar detección de colisiones"""
        self.simulator.show_collision = self.collision_var.get()
        self.update_visualization()

    def update_speed(self, value):
        """Actualizar velocidad de animación"""
        self.simulator.animation_speed = float(value)

    def update_robot_info(self):
        """Actualizar información del robot"""
        info_text = "🤖 ROBOT SCARA RPR\n"
        info_text += "=" * 30 + "\n\n"
        info_text += f"Eslabones: {len(self.simulator.links)}\n"
        info_text += "Grados de libertad: 3\n"
        info_text += "  - 2 articulaciones rotacionales (R)\n"
        info_text += "  - 1 articulación prismática (P)\n\n"

        info_text += "PARÁMETROS:\n"
        info_text += "-" * 20 + "\n"
        info_text += f"Brazo 1: 0.350 m\n"
        info_text += f"Brazo 2: 0.300 m\n"
        info_text += f"Rango Z: 0.0 - 0.2 m\n\n"

        info_text += "ARTICULACIONES:\n"
        info_text += "-" * 20 + "\n"
        for i, link in enumerate(self.simulator.links):
            joint_type = "Revoluto" if link.joint_type == JointType.REVOLUTE else \
                "Prismático" if link.joint_type == JointType.PRISMATIC else "Fijo"
            info_text += f"{i + 1}. {link.name} ({joint_type})\n"

        self.info_text.delete(1.0, tk.END)
        self.info_text.insert(1.0, info_text)

    def update_visualization(self):
        """Actualizar visualización 3D"""
        self.simulator.visualize(canvas=self.canvas)

    def generate_trajectory(self):
        """Generar trayectoria de prueba"""
        if not self.simulator.links:
            messagebox.showwarning("Advertencia", "Primero carga un robot")
            return

        self.trajectory = self.simulator.generate_test_trajectory()
        messagebox.showinfo("Trayectoria", f"Trayectoria generada: {len(self.trajectory)} puntos")

    def run_animation(self):
        """Ejecutar animación"""
        if not hasattr(self, 'trajectory'):
            messagebox.showwarning("Advertencia", "Primero genera una trayectoria")
            return

        import threading
        self.simulator.animation_running = True
        thread = threading.Thread(target=self._run_animation_thread)
        thread.daemon = True
        thread.start()

    def _run_animation_thread(self):
        """Ejecutar animación en hilo separado"""
        n_points = len(self.trajectory)
        delay = 5.0 / n_points * self.simulator.animation_speed

        for i, point in enumerate(self.trajectory):
            if not self.simulator.animation_running:
                break

            self.simulator.set_all_joints(point)
            # Actualizar en el hilo principal
            self.root.after(0, self.update_visualization)
            time.sleep(delay)

        self.simulator.animation_running = False

    def stop_animation(self):
        """Detener animación"""
        self.simulator.animation_running = False

    def load_preset(self, preset_type):
        """Cargar robot predefinido"""
        if preset_type == "scara":
            success = self.simulator.create_scara_robot()
            if success:
                self.update_joint_controls()
                self.update_robot_info()
                self.update_visualization()
                messagebox.showinfo("Éxito", "Robot SCARA RPR cargado correctamente!")

    def run(self):
        """Ejecutar aplicación"""
        try:
            self.root.mainloop()
        except Exception as e:
            print(f"Error en la aplicación: {e}")
            import traceback
            traceback.print_exc()


def main():
    """Función principal"""
    try:
        print("Iniciando simulador de robot SCARA RPR...")
        app = RobotSimulatorGUI()
        app.run()
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()