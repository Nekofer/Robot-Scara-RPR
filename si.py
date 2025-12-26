# robot_scara_rpr_tictactoe_corregido.py
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import tkinter as tk
from tkinter import ttk
import math
import time
import threading
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


# ============================================
# CLASE DE SIMULACIÓN DE MOTORES
# ============================================

class SimuladorMotor:
    """Clase base para simulación de motores"""

    def __init__(self, nombre):
        self.nombre = nombre
        self.posicion_actual = 0.0
        self.estado = "LISTO"

    def mover_a(self, posicion_objetivo):
        """Mover a posición objetivo"""
        print(f"  {self.nombre}: Moviendo a {posicion_objetivo:.3f}")
        self.posicion_actual = posicion_objetivo
        self.estado = "LISTO"
        time.sleep(0.1)
        return True


class SimuladorMotorPasos(SimuladorMotor):
    """Simulador de motor a pasos NEMA (Base)"""

    def __init__(self):
        super().__init__("Motor a Pasos NEMA (Base)")
        self.pasos_por_rev = 200

    def mover_a_angulo(self, angulo_rad):
        """Mover a ángulo específico"""
        self.estado = "MOVIENDO"
        angulo_grados = math.degrees(angulo_rad)
        print(f"  {self.nombre}: {angulo_grados:.1f}°")
        self.mover_a(angulo_rad)
        return True


class SimuladorServoPrismatico(SimuladorMotor):
    """Simulador de servo para eje prismático"""

    def __init__(self):
        super().__init__("Servo Prismático (Eje Z)")
        self.rango_min = 0.0
        self.rango_max = 0.2

    def mover_a_posicion(self, posicion_m):
        """Mover a posición lineal"""
        self.estado = "MOVIENDO"
        # Validar límites de seguridad
        posicion_m = max(self.rango_min, min(posicion_m, self.rango_max))
        print(f"  {self.nombre}: {posicion_m:.3f}m")
        self.mover_a(posicion_m)
        return True


class SimuladorMotorDC(SimuladorMotor):
    """Simulador de motor DC (Codo)"""

    def __init__(self):
        super().__init__("Motor DC (Codo)")
        self.voltaje_nominal = 12.0

    def mover_a_angulo(self, angulo_rad):
        """Mover a ángulo específico"""
        self.estado = "MOVIENDO"
        angulo_grados = math.degrees(angulo_rad)
        print(f"  {self.nombre}: {angulo_grados:.1f}°")
        self.mover_a(angulo_rad)
        return True


class SimuladorGripper(SimuladorMotor):
    """Simulador de gripper en efector final"""

    def __init__(self):
        super().__init__("Gripper del Efector")
        self.abierto_angulo = 45  # grados
        self.cerrado_angulo = 0  # grados
        self.tiene_ficha = False

    def abrir(self):
        """Abrir gripper"""
        print(f"  {self.nombre}: Abriendo gripper")
        self.posicion_actual = math.radians(self.abierto_angulo)
        self.tiene_ficha = False
        self.estado = "ABIERTO"
        time.sleep(0.2)
        return True

    def cerrar(self):
        """Cerrar gripper"""
        print(f"  {self.nombre}: Cerrando gripper")
        self.posicion_actual = math.radians(self.cerrado_angulo)
        self.tiene_ficha = True
        self.estado = "CERRADO"
        time.sleep(0.2)
        return True


# ============================================
# ROBOT SCARA RPR CORREGIDO
# ============================================

class RobotSCARARPR:
    """Robot SCARA RPR corregido para tomar fichas de un solo lugar"""

    def __init__(self):
        # Parámetros físicos del robot
        self.L1 = 0.35  # Longitud primer brazo (m)
        self.L2 = 0.30  # Longitud segundo brazo (m)
        self.d3_min = 0.0  # Altura mínima del prismático (m)
        self.d3_max = 0.2  # Altura máxima del prismático (m)

        # Límites de seguridad articulares
        self.limites = {
            "q1": (-math.pi, math.pi),  # Base: ±180°
            "q2": (-math.pi / 2, math.pi / 2),  # Codo: ±90°
            "d3": (self.d3_min, self.d3_max)  # Prismático
        }

        # Simuladores de motores
        self.motor_base = SimuladorMotorPasos()  # Motor a pasos NEMA para base
        self.servo_z = SimuladorServoPrismatico()  # Servo para eje prismático
        self.motor_codo = SimuladorMotorDC()  # Motor DC para codo
        self.gripper = SimuladorGripper()  # Gripper en efector final

        # Estado actual del robot
        self.q1 = 0.0  # Ángulo base (rad)
        self.d3 = 0.1  # Posición prismático (m)
        self.q2 = 0.0  # Ángulo codo (rad)

        # POSICIONES FIJAS CORREGIDAS
        self.home_position = [0.0, 0.15, 0.0]  # [q1, d3, q2] - Posición de espera
        self.pick_position = [0.3, 0.0, 0.15]  # Posición para AGARRAR fichas (x,y,z) - SIEMPRE LA MISMA
        self.pick_height_low = 0.01  # Altura para agarrar ficha
        self.drop_height = 0.02  # Altura para soltar ficha en tablero

        # Para animación
        self.trayectoria = []
        self.paso_actual = 0
        self.en_movimiento = False
        self.recolectando_ficha = False

        # Sistema de seguridad
        self.estado_seguridad = "NORMAL"

        print("🤖 Robot SCARA RPR inicializado")
        print(f"  Configuración: Revoluta-Prismática-Revoluta")
        print(f"  L1 = {self.L1}m, L2 = {self.L2}m")
        print(f"  Rango Z: [{self.d3_min}, {self.d3_max}]m")
        print(f"  Punto de recogida: {self.pick_position}")

    def verificar_limites_seguridad(self, q1, d3, q2):
        """Verificar que las posiciones estén dentro de límites seguros"""
        if not (self.limites["q1"][0] <= q1 <= self.limites["q1"][1]):
            print(f"⚠️ q1 ({math.degrees(q1):.1f}°) fuera de límites")
            return False

        if not (self.limites["d3"][0] <= d3 <= self.limites["d3"][1]):
            print(f"⚠️ d3 ({d3:.3f}m) fuera de límites")
            return False

        if not (self.limites["q2"][0] <= q2 <= self.limites["q2"][1]):
            print(f"⚠️ q2 ({math.degrees(q2):.1f}°) fuera de límites")
            return False

        return True

    def cinematica_directa(self):
        """Cinemática directa: articular -> cartesiano"""
        x = self.L1 * math.cos(self.q1) + self.L2 * math.cos(self.q1 + self.q2)
        y = self.L1 * math.sin(self.q1) + self.L2 * math.sin(self.q1 + self.q2)
        z = self.d3  # El eje prismático controla directamente Z

        return [x, y, z]

    def cinematica_inversa(self, x, y, z):
        """Cinemática inversa: cartesiano -> articular"""
        # Calcular distancia al origen en plano XY
        r = math.sqrt(x ** 2 + y ** 2)

        # Verificar alcanzabilidad
        if r > (self.L1 + self.L2) or r < abs(self.L1 - self.L2):
            print(f"❌ Punto ({x:.3f}, {y:.3f}) fuera de alcance (r={r:.3f}m)")
            return None

        # Calcular q2 (codo) usando ley de cosenos
        cos_q2 = (r ** 2 - self.L1 ** 2 - self.L2 ** 2) / (2 * self.L1 * self.L2)
        cos_q2 = max(-1.0, min(1.0, cos_q2))
        q2 = math.acos(cos_q2)

        # Dos soluciones: codo arriba (+) y codo abajo (-)
        # Usamos codo abajo para mejor alcance
        q2 = -q2

        # Calcular q1 (base)
        beta = math.atan2(y, x)
        phi = math.atan2(self.L2 * math.sin(q2), self.L1 + self.L2 * math.cos(q2))
        q1 = beta - phi

        # d3 es directamente Z (prismático)
        d3 = max(self.d3_min, min(z, self.d3_max))

        # Normalizar ángulos
        q1 = ((q1 + math.pi) % (2 * math.pi)) - math.pi
        q2 = ((q2 + math.pi) % (2 * math.pi)) - math.pi

        # Verificar seguridad
        if not self.verificar_limites_seguridad(q1, d3, q2):
            return None

        return [q1, d3, q2]

    def mover_a_posicion_cartesiana(self, x, y, z, callback=None):
        """Mover efector a posición cartesiana"""
        print(f"\n🎯 Moviendo a: X={x:.3f}m, Y={y:.3f}m, Z={z:.3f}m")

        # Calcular cinemática inversa
        articulaciones = self.cinematica_inversa(x, y, z)
        if articulaciones is None:
            print("❌ Posición no alcanzable")
            return False

        # Mover motores
        self.mover_motores(*articulaciones)

        if callback:
            callback()

        return True

    def mover_motores(self, q1, d3, q2):
        """Mover todos los motores"""
        self.en_movimiento = True

        # Mover motor base
        self.motor_base.mover_a_angulo(q1)

        # Mover servo prismático
        self.servo_z.mover_a_posicion(d3)

        # Mover motor DC del codo
        self.motor_codo.mover_a_angulo(q2)

        # Actualizar estado del robot
        self.q1 = q1
        self.d3 = d3
        self.q2 = q2

        self.en_movimiento = False
        return True

    def agarrar_ficha(self):
        """Secuencia para agarrar una ficha del punto fijo"""
        print("\n" + "=" * 50)
        print("🔄 AGARRANDO FICHA DEL PUNTO FIJO")
        print("=" * 50)

        self.recolectando_ficha = True

        # 1. Ir al punto de recogida (alto)
        print("\n📦 1. Posicionarse sobre punto de recogida")
        self.mover_a_posicion_cartesiana(*self.pick_position)

        # 2. Abrir gripper
        print("\n🖐️ 2. Abrir gripper")
        self.gripper.abrir()

        # 3. Bajar para agarrar
        print("\n⬇️ 3. Bajar para agarrar ficha")
        pos_baja = self.pick_position.copy()
        pos_baja[2] = self.pick_height_low
        self.mover_a_posicion_cartesiana(*pos_baja)

        # 4. Cerrar gripper (agarrar ficha)
        print("\n✊ 4. Cerrar gripper (agarrar ficha)")
        self.gripper.cerrar()

        # 5. Subir con ficha
        print("\n⬆️ 5. Subir con ficha")
        self.mover_a_posicion_cartesiana(*self.pick_position)

        print("\n✅ FICHA AGARRADA")
        print("=" * 50)

        self.recolectando_ficha = False
        return True

    def colocar_ficha(self, posicion_destino, callback=None):
        """Secuencia para colocar ficha en posición destino"""
        print("\n" + "=" * 50)
        print(f"🎯 COLOCANDO FICHA EN POSICIÓN")
        print(f"   Destino: X={posicion_destino[0]:.3f}m, Y={posicion_destino[1]:.3f}m")
        print("=" * 50)

        # 6. Ir a posición alta sobre destino
        print("\n🎯 6. Mover sobre destino")
        pos_alta = posicion_destino.copy()
        pos_alta[2] = 0.15  # Alta sobre el tablero
        self.mover_a_posicion_cartesiana(*pos_alta)

        # 7. Bajar para soltar
        print("\n⬇️ 7. Bajar para soltar ficha")
        pos_soltar = posicion_destino.copy()
        pos_soltar[2] = self.drop_height
        self.mover_a_posicion_cartesiana(*pos_soltar)

        # 8. Abrir gripper (soltar ficha)
        print("\n🖐️ 8. Abrir gripper (soltar ficha)")
        self.gripper.abrir()

        # 9. Subir después de soltar
        print("\n⬆️ 9. Subir después de soltar")
        self.mover_a_posicion_cartesiana(*pos_alta)

        # 10. Volver a home
        print("\n🏠 10. Volver a posición home")
        self.mover_a_posicion_cartesiana(0, 0, 0.15)

        print("\n✅ FICHA COLOCADA")
        print("=" * 50)

        if callback:
            callback()

        return True

    def secuencia_completa(self, posicion_destino, callback=None):
        """Secuencia completa: agarrar ficha y colocarla"""

        def ejecutar_secuencia():
            # Fase 1: Agarrar ficha
            self.agarrar_ficha()

            # Fase 2: Colocar ficha
            self.colocar_ficha(posicion_destino, callback)

        # Ejecutar en hilo separado
        hilo = threading.Thread(target=ejecutar_secuencia)
        hilo.start()

        return True

    def dibujar_robot(self, ax):
        """Dibujar robot SCARA RPR en gráfico 3D"""
        # Calcular posiciones de articulaciones
        posiciones = []

        # Base (origen)
        pos_base = np.array([0.0, 0.0, 0.0])
        posiciones.append(pos_base.copy())

        # Posición del hombro (misma altura que base, gira con q1)
        pos_hombro = pos_base + np.array([
            self.L1 * math.cos(self.q1),
            self.L1 * math.sin(self.q1),
            0.0
        ])
        posiciones.append(pos_hombro.copy())

        # Posición del codo (misma altura, gira con q1+q2)
        pos_codo = pos_hombro + np.array([
            self.L2 * math.cos(self.q1 + self.q2),
            self.L2 * math.sin(self.q1 + self.q2),
            0.0
        ])
        posiciones.append(pos_codo.copy())

        # Efector final (baja en Z según d3)
        pos_efector = pos_codo + np.array([0.0, 0.0, self.d3])
        posiciones.append(pos_efector.copy())

        # Dibujar eslabones
        colores = ['#FF6B6B', '#4ECDC4', '#45B7D1']
        grosor = [4, 4, 6]  # Eje Z más grueso

        for i in range(len(posiciones) - 1):
            inicio = posiciones[i]
            fin = posiciones[i + 1]

            # Línea del eslabón
            ax.plot([inicio[0], fin[0]], [inicio[1], fin[1]], [inicio[2], fin[2]],
                    color=colores[i], linewidth=grosor[i], solid_capstyle='round')

            # Articulación
            tamano_marcador = 120 if i < 2 else 100
            ax.scatter(*inicio, color=colores[i], s=tamano_marcador, edgecolor='black',
                       linewidth=2, alpha=0.9, zorder=5)

        # Efector final con gripper
        color_gripper = '#FFD166' if not self.gripper.tiene_ficha else '#FF9E6D'
        ax.scatter(*pos_efector, color=color_gripper, s=180, marker='s',
                   edgecolor='black', linewidth=2, label='Efector', zorder=10)

        # Dibujar gripper
        angulo_gripper = self.gripper.posicion_actual
        tamano_gripper = 0.02

        if angulo_gripper > 0:  # Gripper abierto
            # Dos "dedos" del gripper
            for signo in [-1, 1]:
                x_g = pos_efector[0] + signo * tamano_gripper * math.cos(angulo_gripper)
                y_g = pos_efector[1] + signo * tamano_gripper * math.sin(angulo_gripper)
                z_g = pos_efector[2]
                ax.scatter(x_g, y_g, z_g, color='#333333', s=80, marker='o')

        # Información de posición
        pos = self.cinematica_directa()
        texto_pos = f'Pos: X={pos[0]:.3f}m, Y={pos[1]:.3f}m, Z={pos[2]:.3f}m'
        ax.text2D(0.05, 0.95, texto_pos, transform=ax.transAxes,
                  fontsize=10, verticalalignment='top',
                  bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))

        # Información de articulaciones
        texto_artic = f'Juntas: q1={math.degrees(self.q1):.1f}°, d3={self.d3:.3f}m, q2={math.degrees(self.q2):.1f}°'
        ax.text2D(0.05, 0.90, texto_artic, transform=ax.transAxes,
                  fontsize=9, verticalalignment='top',
                  bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))

        # Dibujar punto de recogida
        ax.scatter(self.pick_position[0], self.pick_position[1], self.pick_position[2],
                   color='green', s=200, marker='*', label='Punto Recogida', zorder=5)

        # Estado
        estado_texto = "CON FICHA" if self.gripper.tiene_ficha else "SIN FICHA"
        color_estado = 'red' if self.gripper.tiene_ficha else 'green'
        ax.text2D(0.05, 0.85, f'Estado: {estado_texto}', transform=ax.transAxes,
                  fontsize=9, verticalalignment='top', color=color_estado,
                  bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))


# ============================================
# TABLERO DE JUEGO DEL GATO CORREGIDO
# ============================================

class TableroGato:
    """Tablero para juego del gato con posiciones corregidas"""

    def __init__(self):
        self.tablero = [[' ' for _ in range(3)] for _ in range(3)]
        self.tamano = 0.25  # 25x25 cm
        self.centro = [0.3, 0.0, 0.0]  # Centro del tablero en coordenadas

        # Generar posiciones de las celdas
        self.posiciones_celdas = self.generar_posiciones_celdas()

    def generar_posiciones_celdas(self):
        """Generar posiciones cartesianas para cada celda"""
        posiciones = {}
        espaciado = self.tamano / 3

        for i in range(3):
            for j in range(3):
                x = self.centro[0] + (j - 1) * espaciado
                y = self.centro[1] + (1 - i) * espaciado
                z = 0.02  # Altura sobre el tablero
                posiciones[(i, j)] = [x, y, z]

        return posiciones

    def dibujar_tablero(self, ax):
        """Dibujar tablero físico en 3D"""
        # Base del tablero (madera)
        medio = self.tamano / 2
        x = [self.centro[0] - medio, self.centro[0] + medio,
             self.centro[0] + medio, self.centro[0] - medio]
        y = [self.centro[1] - medio, self.centro[1] - medio,
             self.centro[1] + medio, self.centro[1] + medio]

        ax.plot_trisurf(x + [x[0]], y + [y[0]], [0, 0, 0, 0, 0],
                        color='#8B4513', alpha=0.8)

        # Líneas del tablero
        tamano_celda = self.tamano / 3
        altura_linea = 0.01

        for i in range(1, 3):
            # Verticales
            x_linea = self.centro[0] - medio + i * tamano_celda
            ax.plot([x_linea, x_linea],
                    [self.centro[1] - medio, self.centro[1] + medio],
                    [altura_linea, altura_linea], 'k-', linewidth=3, alpha=0.8)
            # Horizontales
            y_linea = self.centro[1] - medio + i * tamano_celda
            ax.plot([self.centro[0] - medio, self.centro[0] + medio],
                    [y_linea, y_linea],
                    [altura_linea, altura_linea], 'k-', linewidth=3, alpha=0.8)

        # Dibujar fichas existentes
        for (i, j), pos in self.posiciones_celdas.items():
            if self.tablero[i][j] == 'X':
                # Dibujar X (humano)
                tamano = 0.015
                ax.plot([pos[0] - tamano, pos[0] + tamano],
                        [pos[1] - tamano, pos[1] + tamano],
                        [pos[2], pos[2]], 'red', linewidth=5)
                ax.plot([pos[0] - tamano, pos[0] + tamano],
                        [pos[1] + tamano, pos[1] - tamano],
                        [pos[2], pos[2]], 'red', linewidth=5)
            elif self.tablero[i][j] == 'O':
                # Dibujar O (robot)
                theta = np.linspace(0, 2 * np.pi, 30)
                radio = 0.015
                x_c = pos[0] + radio * np.cos(theta)
                y_c = pos[1] + radio * np.sin(theta)
                ax.plot(x_c, y_c, np.full_like(x_c, pos[2]),
                        'blue', linewidth=5)


# ============================================
# INTERFAZ DE SIMULACIÓN CORREGIDA
# ============================================

class SimuladorRobotSCARACorregido:
    """Interfaz gráfica corregida"""

    def __init__(self):
        # Inicializar componentes
        self.robot = RobotSCARARPR()
        self.tablero = TableroGato()
        self.jugador_actual = 'X'  # Humano empieza
        self.juego_activo = True
        self.turno_robot_en_progreso = False

        # Crear ventana principal
        self.ventana = tk.Tk()
        self.ventana.title("🤖 Robot SCARA RPR - Juego del Gato (Corregido)")
        self.ventana.geometry("1300x800")

        # Configurar interfaz
        self.configurar_interfaz()

        # Iniciar loop de animación
        self.bucle_animacion()

    def configurar_interfaz(self):
        """Configurar interfaz de usuario"""
        # Frame principal
        frame_principal = ttk.Frame(self.ventana)
        frame_principal.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # Panel izquierdo - Controles
        panel_izquierdo = ttk.Frame(frame_principal, width=400)
        panel_izquierdo.pack(side=tk.LEFT, fill=tk.BOTH)
        panel_izquierdo.pack_propagate(False)

        # Panel derecho - Visualización 3D
        panel_derecho = ttk.Frame(frame_principal)
        panel_derecho.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # ===== TÍTULO Y ESTADO =====
        frame_titulo = ttk.Frame(panel_izquierdo)
        frame_titulo.pack(fill=tk.X, pady=(0, 10))

        titulo = tk.Label(frame_titulo, text="ROBOT SCARA RPR",
                          font=('Arial', 18, 'bold'), foreground='darkblue')
        titulo.pack()

        subtitulo = tk.Label(frame_titulo, text="Todas las fichas se toman del MISMO punto",
                             font=('Arial', 11), foreground='darkred')
        subtitulo.pack()

        # ===== TABLERO DE JUEGO =====
        frame_juego = ttk.LabelFrame(panel_izquierdo, text="🎮 JUEGO DEL GATO", padding=15)
        frame_juego.pack(fill=tk.X, pady=5)

        # Etiqueta de estado
        self.var_estado = tk.StringVar(value="Tu turno (X) - Selecciona una celda")
        etiqueta_estado = tk.Label(frame_juego, textvariable=self.var_estado,
                                   font=('Arial', 11, 'bold'), foreground='#2ECC71')
        etiqueta_estado.pack(pady=(0, 10))

        # Frame para el tablero
        frame_tablero = ttk.Frame(frame_juego)
        frame_tablero.pack()

        # Crear botones del tablero
        self.botones = []
        for i in range(3):
            fila_frame = ttk.Frame(frame_tablero)
            fila_frame.pack()
            fila_botones = []
            for j in range(3):
                boton = tk.Button(fila_frame, text=" ", font=('Arial', 24, 'bold'),
                                  width=3, height=1, bg='#ECF0F1',
                                  command=lambda r=i, c=j: self.movimiento_humano(r, c))
                boton.pack(side=tk.LEFT, padx=2, pady=2)
                fila_botones.append(boton)
            self.botones.append(fila_botones)

        # Controles del juego
        frame_controles = ttk.Frame(frame_juego)
        frame_controles.pack(fill=tk.X, pady=10)

        tk.Button(frame_controles, text="🔄 Nuevo Juego", font=('Arial', 10),
                  command=self.nuevo_juego).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        tk.Button(frame_controles, text="🏠 Ir a Home", font=('Arial', 10),
                  command=self.ir_a_home).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        # ===== INFORMACIÓN DEL ROBOT =====
        frame_robot = ttk.LabelFrame(panel_izquierdo, text="🤖 ESTADO DEL ROBOT", padding=15)
        frame_robot.pack(fill=tk.X, pady=5)

        # Posición actual
        self.var_posicion = tk.StringVar(value="Efector: X=0.000m, Y=0.000m, Z=0.100m")
        etiqueta_pos = tk.Label(frame_robot, textvariable=self.var_posicion,
                                font=('Consolas', 10), bg='#F7DC6F', padx=5, pady=2)
        etiqueta_pos.pack(anchor=tk.W, fill=tk.X, pady=2)

        # Estado de ficha
        self.var_ficha = tk.StringVar(value="Estado: SIN FICHA")
        etiqueta_ficha = tk.Label(frame_robot, textvariable=self.var_ficha,
                                  font=('Arial', 10, 'bold'), foreground='green')
        etiqueta_ficha.pack(anchor=tk.W, pady=2)

        # Punto de recogida
        pick_info = f"Punto Recogida: X={self.robot.pick_position[0]:.2f}m, Y={self.robot.pick_position[1]:.2f}m"
        tk.Label(frame_robot, text=pick_info, font=('Arial', 9),
                 foreground='darkgreen').pack(anchor=tk.W)

        # ===== SISTEMA DE SEGURIDAD =====
        frame_seg = ttk.LabelFrame(panel_izquierdo, text="🛡️ SISTEMA DE SEGURIDAD", padding=15)
        frame_seg.pack(fill=tk.X, pady=5)

        self.var_seguridad = tk.StringVar(value="Estado: NORMAL")
        etiqueta_seg = tk.Label(frame_seg, textvariable=self.var_seguridad,
                                font=('Arial', 10, 'bold'), foreground='green')
        etiqueta_seg.pack(anchor=tk.W)

        # Límites articulares
        limites_texto = f"Límites: q1=±180°, q2=±90°, d3=[0, {self.robot.d3_max}]m"
        tk.Label(frame_seg, text=limites_texto, font=('Arial', 9)).pack(anchor=tk.W)

        # ===== INFORMACIÓN =====
        frame_info = ttk.LabelFrame(panel_izquierdo, text="📋 INFORMACIÓN", padding=15)
        frame_info.pack(fill=tk.BOTH, expand=True, pady=5)

        info_texto = """🤖 ROBOT SCARA RPR:
• Configuración: Revoluta-Prismática-Revoluta
• TODAS las fichas se toman del MISMO punto
• Secuencia corregida: Home → Recoger → Colocar → Home

🎮 CÓMO JUGAR:
1. Haz clic en una celda para X
2. Robot AGARRARÁ ficha del punto fijo
3. Robot COLOCARÁ ficha en la celda seleccionada
4. Observa la animación 3D completa

⚙️ SECUENCIA CORREGIDA:
1. Ir a punto de recogida (siempre el mismo)
2. Bajar y agarrar ficha
3. Ir a posición sobre celda destino
4. Bajar y soltar ficha
5. Volver a posición home"""

        etiqueta_info = tk.Label(frame_info, text=info_texto, justify=tk.LEFT,
                                 font=('Arial', 9))
        etiqueta_info.pack(anchor=tk.NW, fill=tk.BOTH, expand=True)

        # ===== VISUALIZACIÓN 3D =====
        self.fig = plt.figure(figsize=(10, 8), dpi=100)
        self.ax = self.fig.add_subplot(111, projection='3d')

        self.lienzo = FigureCanvasTkAgg(self.fig, panel_derecho)
        self.lienzo.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Dibujar escena inicial
        self.dibujar_escena()

    def dibujar_escena(self):
        """Dibujar toda la escena 3D"""
        # Limpiar y configurar
        self.ax.clear()

        # Configurar vista 3D
        self.ax.set_xlim([-0.5, 0.8])
        self.ax.set_ylim([-0.5, 0.5])
        self.ax.set_zlim([0, 0.3])
        self.ax.set_xlabel('X (m)', fontsize=10)
        self.ax.set_ylabel('Y (m)', fontsize=10)
        self.ax.set_zlabel('Z (m)', fontsize=10)

        titulo = "Robot SCARA RPR - Todas las fichas del MISMO punto"
        self.ax.set_title(titulo, fontsize=12, fontweight='bold', color='darkblue')

        self.ax.grid(True, alpha=0.3, color='gray')

        # Dibujar tablero
        self.tablero.dibujar_tablero(self.ax)

        # Dibujar robot
        self.robot.dibujar_robot(self.ax)

        # Actualizar lienzo
        self.lienzo.draw()

        # Actualizar información en interfaz
        self.actualizar_informacion()

    def actualizar_informacion(self):
        """Actualizar toda la información en la interfaz"""
        # Posición del efector
        pos = self.robot.cinematica_directa()
        self.var_posicion.set(f"Efector: X={pos[0]:.3f}m, Y={pos[1]:.3f}m, Z={pos[2]:.3f}m")

        # Estado de ficha
        estado_ficha = "CON FICHA" if self.robot.gripper.tiene_ficha else "SIN FICHA"
        color_ficha = 'red' if self.robot.gripper.tiene_ficha else 'green'
        self.var_ficha.set(f"Estado: {estado_ficha}")

        # Seguridad
        color_seg = 'green' if self.robot.estado_seguridad == "NORMAL" else 'red'
        self.var_seguridad.set(f"Estado: {self.robot.estado_seguridad}")

        # Actualizar botones del tablero
        self.actualizar_botones()

        # Actualizar estado del juego
        self.actualizar_estado_juego()

    def actualizar_botones(self):
        """Actualizar estado de los botones del tablero"""
        for i in range(3):
            for j in range(3):
                texto = self.tablero.tablero[i][j]
                self.botones[i][j].config(text=texto)

                # Configurar colores y estados
                if texto == 'X':
                    self.botones[i][j].config(bg='#FFB8B8', state=tk.DISABLED)
                elif texto == 'O':
                    self.botones[i][j].config(bg='#B8D4FF', state=tk.DISABLED)
                else:
                    if (not self.juego_activo or
                            self.robot.en_movimiento or
                            self.turno_robot_en_progreso or
                            self.jugador_actual != 'X'):
                        self.botones[i][j].config(bg='#ECF0F1', state=tk.DISABLED)
                    else:
                        self.botones[i][j].config(bg='#ECF0F1', state=tk.NORMAL)

    def actualizar_estado_juego(self):
        """Actualizar estado del juego en la interfaz"""
        if not self.juego_activo:
            ganador = self.verificar_ganador()
            if ganador == 'X':
                self.var_estado.set("¡Ganaste! 🎉")
            elif ganador == 'O':
                self.var_estado.set("¡Gana el Robot! 🤖")
            else:
                self.var_estado.set("¡Empate! 🤝")
        else:
            if self.turno_robot_en_progreso:
                self.var_estado.set("🤖 Robot en movimiento...")
            elif self.jugador_actual == 'X':
                self.var_estado.set("Tu turno (X) - Selecciona una celda")
            else:
                self.var_estado.set("Turno del Robot (O)")

    def movimiento_humano(self, fila, columna):
        """Manejar movimiento del humano"""
        if (self.robot.en_movimiento or
                not self.juego_activo or
                self.jugador_actual != 'X' or
                self.tablero.tablero[fila][columna] != ' ' or
                self.turno_robot_en_progreso):
            return

        print(f"\n{'=' * 60}")
        print(f"MOVIMIENTO HUMANO: Celda ({fila}, {columna})")
        print('=' * 60)

        # Actualizar tablero
        self.tablero.tablero[fila][columna] = 'X'

        # Verificar si el juego terminó
        if self.verificar_ganador():
            self.juego_activo = False
            self.dibujar_escena()
            return

        # Cambiar turno
        self.jugador_actual = 'O'
        self.dibujar_escena()

        # Turno del robot después de un breve retraso
        self.ventana.after(1000, self.turno_robot)

    def turno_robot(self):
        """Turno del robot"""
        if not self.juego_activo or self.jugador_actual != 'O' or self.turno_robot_en_progreso:
            return

        self.turno_robot_en_progreso = True
        self.actualizar_estado_juego()

        print(f"\n{'=' * 60}")
        print("TURNO DEL ROBOT")
        print('=' * 60)

        # Encontrar movimiento para el robot
        movimiento = self.encontrar_movimiento_robot()
        if movimiento:
            fila, columna = movimiento
            print(f"Robot jugará en celda ({fila}, {columna})")

            # Obtener posición de destino en el tablero
            posicion_destino = self.tablero.posiciones_celdas[(fila, columna)]

            # Actualizar tablero visualmente (pero aún no físicamente)
            self.tablero.tablero[fila][columna] = 'O'
            self.dibujar_escena()

            # Ejecutar secuencia física del robot
            def despues_del_movimiento():
                print(f"\n✅ Robot completó movimiento en ({fila}, {columna})")

                # Verificar si el juego terminó
                if self.verificar_ganador():
                    self.juego_activo = False
                else:
                    # Cambiar turno de vuelta al humano
                    self.jugador_actual = 'X'

                self.turno_robot_en_progreso = False
                self.dibujar_escena()

            # Ejecutar secuencia completa del robot
            self.robot.secuencia_completa(posicion_destino, despues_del_movimiento)

    def encontrar_movimiento_robot(self):
        """Encontrar movimiento para el robot (algoritmo simple)"""
        # Buscar celda vacía
        celdas_vacias = []
        for i in range(3):
            for j in range(3):
                if self.tablero.tablero[i][j] == ' ':
                    celdas_vacias.append((i, j))

        if not celdas_vacias:
            return None

        # Prioridad: centro, esquinas, luego otras
        prioridades = [(1, 1),  # Centro
                       (0, 0), (0, 2), (2, 0), (2, 2),  # Esquinas
                       (0, 1), (1, 0), (1, 2), (2, 1)]  # Lados

        for pos in prioridades:
            if pos in celdas_vacias:
                return pos

        return celdas_vacias[0]

    def verificar_ganador(self):
        """Verificar si hay un ganador"""
        tablero = self.tablero.tablero

        # Filas
        for i in range(3):
            if tablero[i][0] == tablero[i][1] == tablero[i][2] != ' ':
                return tablero[i][0]

        # Columnas
        for j in range(3):
            if tablero[0][j] == tablero[1][j] == tablero[2][j] != ' ':
                return tablero[0][j]

        # Diagonales
        if tablero[0][0] == tablero[1][1] == tablero[2][2] != ' ':
            return tablero[0][0]
        if tablero[0][2] == tablero[1][1] == tablero[2][0] != ' ':
            return tablero[0][2]

        # Empate
        if all(tablero[i][j] != ' ' for i in range(3) for j in range(3)):
            return 'Empate'

        return None

    def nuevo_juego(self):
        """Iniciar nuevo juego"""
        print("\n" + "=" * 60)
        print("NUEVO JUEGO")
        print("=" * 60)

        # Reiniciar tablero
        self.tablero = TableroGato()
        self.jugador_actual = 'X'
        self.juego_activo = True
        self.turno_robot_en_progreso = False

        # Reiniciar robot
        self.robot = RobotSCARARPR()

        # Actualizar display
        self.dibujar_escena()

    def ir_a_home(self):
        """Mover robot a posición home"""
        print("\n" + "=" * 60)
        print("MOVIENDO A HOME")
        print("=" * 60)
        self.robot.mover_a_posicion_cartesiana(0, 0, 0.15)
        self.dibujar_escena()

    def bucle_animacion(self):
        """Loop principal de animación"""
        # Actualizar visualización periódicamente
        self.dibujar_escena()

        # Programar próximo frame
        self.ventana.after(100, self.bucle_animacion)

    def ejecutar(self):
        """Ejecutar aplicación"""
        try:
            print("=" * 70)
            print("🤖 ROBOT SCARA RPR - VERSIÓN CORREGIDA")
            print("=" * 70)
            print("\n✅ CORRECCIÓN APLICADA:")
            print("  • Todas las fichas se toman del MISMO punto de recogida")
            print("  • Secuencia: Home → Punto Recogida → Celda Destino → Home")
            print("  • Punto de recogida fijo en:", self.robot.pick_position)
            print("\n📋 SECUENCIA CORREGIDA:")
            print("  1. Robot en HOME")
            print("  2. Ir a punto de recogida (siempre el mismo)")
            print("  3. Bajar, agarrar ficha, subir")
            print("  4. Ir sobre celda destino en tablero")
            print("  5. Bajar, soltar ficha, subir")
            print("  6. Volver a HOME")
            print("\n🎮 ¡Listo para jugar!")

            self.ventana.mainloop()
        except Exception as e:
            print(f"❌ Error: {e}")
            import traceback
            traceback.print_exc()


# ============================================
# EJECUCIÓN PRINCIPAL
# ============================================

if __name__ == "__main__":
    print("\n🚀 INICIANDO ROBOT SCARA RPR - VERSIÓN CORREGIDA")
    print("=" * 70)

    # Crear y ejecutar simulador
    simulador = SimuladorRobotSCARACorregido()

    print("\n📋 INSTRUCCIONES:")
    print("1. Haz clic en una celda vacía para colocar tu X")
    print("2. El robot AGARRARÁ una ficha del punto fijo de recogida")
    print("3. El robot COLOCARÁ la ficha en la celda seleccionada")
    print("4. Todas las fichas 'O' vienen del mismo lugar")
    print("=" * 70 + "\n")

    simulador.ejecutar()