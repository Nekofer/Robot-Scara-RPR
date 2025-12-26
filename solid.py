import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d import art3d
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
        self.length = float(length)  # Asegurar que sea float
        self.mass = float(mass)  # Asegurar que sea float
        self.com = np.array(com, dtype=float)  # Asegurar tipo float
        self.color = color if color is not None else np.array([0.5, 0.5, 0.5], dtype=float)
        self.joint_type = JointType.REVOLUTE
        self.joint_axis = np.array([0, 0, 1], dtype=float)  # Default Z-axis

    def set_joint(self, joint_type, axis=None):
        self.joint_type = joint_type
        if axis is not None:
            self.joint_axis = np.array(axis, dtype=float)


class RobotSimulator:
    def __init__(self):
        self.links = []
        self.joint_angles = []
        self.base_position = np.array([0.0, 0.0, 0.0], dtype=float)  # Asegurar float
        self.fig = None
        self.ax = None
        self.canvas = None

        # Configuración de visualización
        self.show_simplified = True
        self.show_collision = True
        self.animation_speed = 1.0
        self.trajectory_points = []

    def add_link(self, link):
        self.links.append(link)
        self.joint_angles.append(0.0)  # Esto ya es float

    def create_scara_robot(self):
        """Crear robot SCARA típico"""
        print("Creando robot SCARA...")
        self.links.clear()
        self.joint_angles.clear()

        # Eslabones SCARA - todos los valores como floats
        base = Link("Base", 0.1, 5.0, [0.0, 0.0, 0.05])
        base.set_joint(JointType.FIXED)
        base.color = np.array([0.3, 0.3, 0.3], dtype=float)
        self.add_link(base)

        shoulder = Link("Hombro", 0.3, 3.0, [0.15, 0.0, 0.0])
        shoulder.set_joint(JointType.REVOLUTE, [0.0, 0.0, 1.0])
        shoulder.color = np.array([0.8, 0.2, 0.2], dtype=float)
        self.add_link(shoulder)

        elbow = Link("Codo", 0.25, 2.0, [0.125, 0.0, 0.0])
        elbow.set_joint(JointType.REVOLUTE, [0.0, 0.0, 1.0])
        elbow.color = np.array([0.2, 0.6, 0.2], dtype=float)
        self.add_link(elbow)

        prismatic = Link("Prismático", 0.1, 1.0, [0.0, 0.0, -0.05])
        prismatic.set_joint(JointType.PRISMATIC, [0.0, 0.0, -1.0])
        prismatic.color = np.array([0.2, 0.2, 0.8], dtype=float)
        self.add_link(prismatic)

        print(f"Robot SCARA creado con {len(self.links)} eslabones")
        return True

    def create_articulated_robot(self):
        """Crear robot articulado (6 DOF)"""
        print("Creando robot articulado...")
        self.links.clear()
        self.joint_angles.clear()

        links_config = [
            ("Base", 0.1, JointType.REVOLUTE, [0.0, 0.0, 1.0], [0.3, 0.3, 0.3]),
            ("Hombro", 0.2, JointType.REVOLUTE, [0.0, 1.0, 0.0], [0.8, 0.2, 0.2]),
            ("Brazo", 0.3, JointType.REVOLUTE, [0.0, 1.0, 0.0], [0.2, 0.6, 0.2]),
            ("Antebrazo", 0.25, JointType.REVOLUTE, [1.0, 0.0, 0.0], [0.2, 0.2, 0.8]),
            ("Muñeca1", 0.05, JointType.REVOLUTE, [0.0, 1.0, 0.0], [0.8, 0.6, 0.2]),
            ("Muñeca2", 0.05, JointType.REVOLUTE, [1.0, 0.0, 0.0], [0.6, 0.2, 0.8]),
            ("Efector", 0.08, JointType.REVOLUTE, [0.0, 0.0, 1.0], [0.9, 0.7, 0.1])
        ]

        for name, length, jtype, axis, color in links_config:
            link = Link(name, length, max(1.0, 5 - len(self.links)), [length / 2, 0.0, 0.0])
            link.set_joint(jtype, axis)
            link.color = np.array(color, dtype=float)
            self.add_link(link)

        print(f"Robot articulado creado con {len(self.links)} eslabones")
        return True

    def create_delta_robot(self):
        """Crear robot delta"""
        print("Creando robot delta...")
        self.links.clear()
        self.joint_angles.clear()

        base = Link("Base", 0.4, 10.0, [0.0, 0.0, 0.0])
        base.set_joint(JointType.FIXED)
        base.color = np.array([0.3, 0.3, 0.3], dtype=float)
        self.add_link(base)

        colors = [
            [0.8, 0.2, 0.2],  # Rojo
            [0.2, 0.6, 0.2],  # Verde
            [0.2, 0.2, 0.8]  # Azul
        ]

        for i in range(3):
            arm = Link(f"Brazo_{i + 1}", 0.3, 2.0, [0.15, 0.0, 0.0])
            arm.set_joint(JointType.REVOLUTE, [0.0, 0.0, 1.0])
            arm.color = np.array(colors[i], dtype=float)
            self.add_link(arm)

            forearm = Link(f"Antebrazo_{i + 1}", 0.4, 1.0, [0.2, 0.0, 0.0])
            forearm.set_joint(JointType.REVOLUTE, [0.0, 1.0, 0.0])
            forearm.color = np.array(colors[i], dtype=float) * 0.7
            self.add_link(forearm)

        print(f"Robot Delta creado con {len(self.links)} eslabones")
        return True

    def create_cartesian_robot(self):
        """Crear robot cartesiano"""
        print("Creando robot cartesiano...")
        self.links.clear()
        self.joint_angles.clear()

        base = Link("Base", 0.5, 15.0, [0.25, 0.0, 0.0])
        base.set_joint(JointType.FIXED)
        base.color = np.array([0.3, 0.3, 0.3], dtype=float)
        self.add_link(base)

        x_axis = Link("Eje_X", 0.4, 8.0, [0.0, 0.2, 0.0])
        x_axis.set_joint(JointType.PRISMATIC, [1.0, 0.0, 0.0])
        x_axis.color = np.array([0.8, 0.2, 0.2], dtype=float)
        self.add_link(x_axis)

        y_axis = Link("Eje_Y", 0.3, 5.0, [0.0, 0.0, 0.15])
        y_axis.set_joint(JointType.PRISMATIC, [0.0, 1.0, 0.0])
        y_axis.color = np.array([0.2, 0.6, 0.2], dtype=float)
        self.add_link(y_axis)

        z_axis = Link("Eje_Z", 0.2, 3.0, [0.0, 0.0, -0.1])
        z_axis.set_joint(JointType.PRISMATIC, [0.0, 0.0, 1.0])
        z_axis.color = np.array([0.2, 0.2, 0.8], dtype=float)
        self.add_link(z_axis)

        print(f"Robot Cartesiano creado con {len(self.links)} eslabones")
        return True

    def forward_kinematics(self, joint_angles=None):
        """Calcular cinemática directa"""
        if joint_angles is None:
            joint_angles = self.joint_angles

        positions = [self.base_position.copy()]
        current_pos = self.base_position.copy().astype(float)  # Asegurar tipo float
        current_rot = np.eye(3).astype(float)  # Asegurar tipo float

        for i, (link, angle) in enumerate(zip(self.links, joint_angles)):
            if link.joint_type == JointType.REVOLUTE:
                # Matriz de rotación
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
                displacement = current_rot @ np.array([link.length, 0.0, 0.0], dtype=float)

            elif link.joint_type == JointType.PRISMATIC:
                displacement = current_rot @ (link.joint_axis * float(angle))
            else:  # FIXED
                displacement = current_rot @ np.array([link.length, 0.0, 0.0], dtype=float)

            # Asegurar que ambos sean float antes de sumar
            current_pos = current_pos.astype(float) + displacement.astype(float)
            positions.append(current_pos.copy())

        return positions

    def check_collision(self, positions):
        """Verificar colisiones simples"""
        if not self.show_collision:
            return False

        # Colisión simple con el suelo
        for pos in positions:
            if pos[2] < 0.0:
                return True

        return False

    def set_joint_angle(self, joint_index, angle):
        """Establecer ángulo de articulación"""
        if 0 <= joint_index < len(self.joint_angles):
            self.joint_angles[joint_index] = float(angle)  # Asegurar float
            return True
        return False

    def set_all_joints(self, angles):
        """Establecer todos los ángulos articulares"""
        if len(angles) == len(self.joint_angles):
            self.joint_angles = [float(angle) for angle in angles]  # Asegurar floats
            return True
        return False

    def draw_robot(self, positions):
        """Dibujar el robot en el gráfico"""
        if self.ax is None:
            return

        self.ax.clear()

        # Dibujar eslabones
        for i in range(len(positions) - 1):
            start = positions[i]
            end = positions[i + 1]

            if i < len(self.links):
                color = self.links[i].color
                # Línea del eslabón con color
                self.ax.plot([start[0], end[0]], [start[1], end[1]], [start[2], end[2]],
                             color=color, linewidth=4,
                             label=f'{self.links[i].name}' if i == 0 else "")

                # Articulación
                joint_type = self.links[i].joint_type
                if joint_type == JointType.REVOLUTE:
                    marker_color = 'red'
                    marker = 'o'
                    marker_size = 80
                elif joint_type == JointType.PRISMATIC:
                    marker_color = 'blue'
                    marker = 's'
                    marker_size = 70
                else:
                    marker_color = 'gray'
                    marker = '^'
                    marker_size = 60

                self.ax.scatter(*start, c=marker_color, s=marker_size, marker=marker, alpha=0.8)

                # Etiqueta de articulación
                type_str = "R" if joint_type == JointType.REVOLUTE else "P" if joint_type == JointType.PRISMATIC else "F"
                self.ax.text(start[0], start[1], start[2] + 0.05,
                             f'J{i + 1}({type_str})', fontsize=8, fontweight='bold')

        # Efector final
        if len(positions) > 0:
            end_effector = positions[-1]
            self.ax.scatter(*end_effector, c='green', s=100, marker='D', label='Efector Final', alpha=0.8)

            # Sistema de coordenadas del efector final
            axis_length = 0.1
            self.ax.quiver(end_effector[0], end_effector[1], end_effector[2],
                           axis_length, 0.0, 0.0, color='r', linewidth=2, alpha=0.7)
            self.ax.quiver(end_effector[0], end_effector[1], end_effector[2],
                           0.0, axis_length, 0.0, color='g', linewidth=2, alpha=0.7)
            self.ax.quiver(end_effector[0], end_effector[1], end_effector[2],
                           0.0, 0.0, axis_length, color='b', linewidth=2, alpha=0.7)

            # Verificar colisiones
            if self.check_collision(positions):
                self.ax.scatter(*end_effector, c='yellow', s=300, marker='*',
                                edgecolors='red', linewidth=2, label='¡COLISIÓN!')

        # Configurar el gráfico
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.set_zlabel('Z (m)')

        robot_name = "Robot"
        if self.links:
            if any("SCARA" in link.name for link in self.links):
                robot_name = "SCARA"
            elif any("Delta" in link.name for link in self.links):
                robot_name = "Delta"
            elif any("Cartesiano" in link.name for link in self.links):
                robot_name = "Cartesiano"
            else:
                robot_name = "Articulado"

        self.ax.set_title(f'Robot {robot_name} - Diagrama Cinemático', fontweight='bold', fontsize=12)
        self.ax.legend()

        # Límites fijos para mejor visualización
        self.ax.set_xlim([-1.0, 1.0])
        self.ax.set_ylim([-1.0, 1.0])
        self.ax.set_zlim([0.0, 1.5])

        self.ax.grid(True, alpha=0.3)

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

    def generate_test_trajectory(self, n_points=50):
        """Generar trayectoria de prueba"""
        trajectory = []

        for i in range(n_points):
            t = i / n_points * 2.0 * np.pi
            point = []

            for j in range(len(self.joint_angles)):
                if self.links[j].joint_type == JointType.REVOLUTE:
                    # Movimiento sinusoidal para articulaciones rotacionales
                    point.append(np.sin(t + j * 0.5) * np.pi / 3.0)
                elif self.links[j].joint_type == JointType.PRISMATIC:
                    # Movimiento lineal para articulaciones prismáticas
                    point.append(np.sin(t + j * 0.5) * 0.15)
                else:
                    point.append(0.0)

            trajectory.append(point)

        return trajectory


class RobotSimulatorGUI:
    def __init__(self):
        self.simulator = RobotSimulator()
        self.root = tk.Tk()
        self.root.title("Simulador de Robots - Diagramas Cinemáticos")
        self.root.geometry("1200x800")

        self.setup_gui()
        # Crear un robot por defecto al iniciar
        self.load_preset("articulated")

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

        # ===== CONTROLES DE ROBOTS =====
        load_frame = ttk.LabelFrame(left_frame, text="Selección de Robot", padding=10)
        load_frame.pack(fill=tk.X, pady=(0, 10))

        ttk.Label(load_frame, text="Robots Predefinidos:", font=('Arial', 10, 'bold')).pack(anchor=tk.W, pady=5)

        # Botones de robots en una grid
        buttons_frame = ttk.Frame(load_frame)
        buttons_frame.pack(fill=tk.X, pady=5)

        ttk.Button(buttons_frame, text="🤖 SCARA",
                   command=lambda: self.load_preset("scara")).pack(fill=tk.X, pady=2)
        ttk.Button(buttons_frame, text="🦾 Articulado",
                   command=lambda: self.load_preset("articulated")).pack(fill=tk.X, pady=2)
        ttk.Button(buttons_frame, text="🔺 Delta",
                   command=lambda: self.load_preset("delta")).pack(fill=tk.X, pady=2)
        ttk.Button(buttons_frame, text="📏 Cartesiano",
                   command=lambda: self.load_preset("cartesian")).pack(fill=tk.X, pady=2)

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
        for i in range(10):
            joint_frame = ttk.Frame(scrollable_frame)
            joint_frame.pack(fill=tk.X, pady=3)

            var = tk.DoubleVar(value=0.0)
            self.joint_vars.append(var)

            # Label con nombre de articulación
            label = ttk.Label(joint_frame, text=f"J{i + 1}:", width=6)
            label.pack(side=tk.LEFT)

            # Slider para controlar la articulación
            scale = ttk.Scale(joint_frame, from_=-180, to=180, orient=tk.HORIZONTAL,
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

    def load_preset(self, preset_type):
        """Cargar robot predefinido"""
        print(f"Cargando robot {preset_type}...")

        success = False
        if preset_type == "scara":
            success = self.simulator.create_scara_robot()
        elif preset_type == "articulated":
            success = self.simulator.create_articulated_robot()
        elif preset_type == "delta":
            success = self.simulator.create_delta_robot()
        elif preset_type == "cartesian":
            success = self.simulator.create_cartesian_robot()

        if success:
            self.update_joint_controls()
            self.update_robot_info()
            self.update_visualization()
            messagebox.showinfo("Éxito", f"Robot {preset_type.capitalize()} cargado correctamente!")
        else:
            messagebox.showerror("Error", f"No se pudo cargar el robot {preset_type}")

    def update_joint_controls(self):
        """Actualizar controles de articulaciones"""
        n_joints = len(self.simulator.joint_angles)
        print(f"Actualizando controles para {n_joints} articulaciones")

        for i in range(10):
            if i < n_joints:
                self.joint_scales[i].config(state=tk.NORMAL)
                # Convertir a grados para display
                current_deg = np.degrees(self.simulator.joint_angles[i])
                self.joint_vars[i].set(current_deg)
                print(f"Articulación {i + 1}: {current_deg:.1f}°")
            else:
                self.joint_scales[i].config(state=tk.DISABLED)
                self.joint_vars[i].set(0.0)

    def update_joint(self, joint_index):
        """Actualizar articulación desde control"""
        if joint_index < len(self.simulator.joint_angles):
            # Convertir de grados a radianes
            angle_deg = self.joint_vars[joint_index].get()
            angle_rad = np.radians(angle_deg)

            print(f"Moviendo articulación {joint_index + 1} a {angle_deg:.1f}° ({angle_rad:.3f} rad)")

            if self.simulator.set_joint_angle(joint_index, angle_rad):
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
        self.reset_all_joints()

    def toggle_collision(self):
        """Alternar detección de colisiones"""
        self.simulator.show_collision = self.collision_var.get()
        self.update_visualization()

    def update_speed(self, value):
        """Actualizar velocidad de animación"""
        self.simulator.animation_speed = float(value)

    def update_robot_info(self):
        """Actualizar información del robot"""
        info_text = "🤖 INFORMACIÓN DEL ROBOT\n"
        info_text += "=" * 30 + "\n\n"
        info_text += f"Eslabones: {len(self.simulator.links)}\n"

        # Contar tipos de articulaciones
        revolute_count = sum(1 for link in self.simulator.links if link.joint_type == JointType.REVOLUTE)
        prismatic_count = sum(1 for link in self.simulator.links if link.joint_type == JointType.PRISMATIC)
        fixed_count = sum(1 for link in self.simulator.links if link.joint_type == JointType.FIXED)

        info_text += f"Grados de libertad: {revolute_count + prismatic_count}\n"
        info_text += f"  - Revolutos: {revolute_count}\n"
        info_text += f"  - Prismáticos: {prismatic_count}\n"
        info_text += f"  - Fijos: {fixed_count}\n\n"

        info_text += "ESLABONES:\n"
        info_text += "-" * 20 + "\n"

        for i, link in enumerate(self.simulator.links):
            joint_type = "Revoluto" if link.joint_type == JointType.REVOLUTE else \
                "Prismático" if link.joint_type == JointType.PRISMATIC else "Fijo"
            info_text += f"{i + 1}. {link.name}\n"
            info_text += f"   Tipo: {joint_type}\n"
            info_text += f"   Longitud: {link.length:.3f} m\n"
            info_text += f"   Masa: {link.mass:.1f} kg\n\n"

        self.info_text.delete(1.0, tk.END)
        self.info_text.insert(1.0, info_text)

    def update_visualization(self):
        """Actualizar visualización 3D"""
        print("Actualizando visualización...")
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
        self.animation_running = True
        thread = threading.Thread(target=self._run_animation_thread)
        thread.daemon = True
        thread.start()

    def _run_animation_thread(self):
        """Ejecutar animación en hilo separado"""
        n_points = len(self.trajectory)
        delay = 5.0 / n_points * self.simulator.animation_speed

        for i, point in enumerate(self.trajectory):
            if not hasattr(self, 'animation_running') or not self.animation_running:
                break

            self.simulator.set_all_joints(point)
            # Actualizar en el hilo principal
            self.root.after(0, self.update_visualization)
            time.sleep(delay)

        self.animation_running = False

    def stop_animation(self):
        """Detener animación"""
        if hasattr(self, 'animation_running'):
            self.animation_running = False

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
        print("Iniciando simulador de robots...")
        app = RobotSimulatorGUI()
        app.run()
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()