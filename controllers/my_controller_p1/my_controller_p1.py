"""
Autora: Cithia Camila Bravo Marmolejo
NUA: 148241
Materia: Robótica Móvil
Docente: Juan Pablo Ignacio Ramírez Paredes
Semestre: Enero-Junio 2026
"""
### Proyecto 1 
from controller import Robot
import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import splprep, splev
import random
import time

# ============================================================
# Radio de rueda y la distancia entre ruedas (m)
r = 0.0975
L = 0.33

# Aquí tenemos las ganancias del controlador:
# Kv controla qué tan rápido avanza según el error de posición
# Kh controla qué tan fuerte corrige el heading (orientación)
Kv = 2.0
Kh = 5.5

# BETA: cuánto “pesa” el vector de evasión sobre la referencia del spline
# (más grande = evita más, pero se puede despegar de la ruta)
BETA = 0.85

# ============================================================
# Aquí tenemos la semilla que ayuda a que cada que corramos el 
# código tengamos diferentes waypoints (y así probar mejor la evasión)
# ============================================================

seed_helper = int(time.time())
random.seed(seed_helper)

# ============================================================
# Inicializamos el robot y los dispositivos (motores, GPS, IMU, sonares)
# ============================================================

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# motores
left = robot.getDevice('left wheel')
right = robot.getDevice('right wheel')

# GPS
gps = robot.getDevice('gps')
gps.enable(timestep)

# La unidad inercial
imu = robot.getDevice('inertial unit')
imu.enable(timestep)

# Los 16 sonares/ultrasónicos del robot
sonars = []
for i in range(16):
    s = robot.getDevice(f"so{i}")
    s.enable(timestep)
    sonars.append(s)

left.setPosition(float('inf'))
right.setPosition(float('inf'))
left.setVelocity(0.0)
right.setVelocity(0.0)

# ============================================================
# Leemos la posición inicial del robot para construir la spline desde ahí
# ============================================================

# Acá los sensores entregan valores válidos
for _ in range(2):
    robot.step(timestep)

pos0 = gps.getValues()
x0, y0 = pos0[0], pos0[1]

S = 6  # Tenemos el “tamaño” del escenario: waypoints dentro de [-S, S]

way_x = [random.uniform(-S, S) for _ in range(10)]
way_y = [random.uniform(-S, S) for _ in range(10)]

# Imprimimos los waypoints para verlos en consola
print("\n=== 10 WAYPOINTS ===")
for i, (wx, wy) in enumerate(zip(way_x, way_y), start=1):
    print(f"WP[{i:02d}] = ({wx:.3f}, {wy:.3f})")
print("====================\n")

# ============================================================
# Spline: Inicio + 10 waypoints
px = [x0] + way_x
py = [y0] + way_y

# Creamos el parámetro temporal t para recorrer la spline en 40s
t = np.linspace(0, 40, len(px))

# Suavisamos
tck, _ = splprep([px, py], u=t, s=0.5)

# ============================================================
# Funciones de conversión y evasión

def vel2wheel(v, omega):
    """
    Aquí tenemos la conversión de velocidad lineal (v) y angular (omega)
    a velocidades de rueda (ur, ul) para un robot diferencial.

    Parámetros:
      v     : velocidad lineal (m/s)
      omega : velocidad angular (rad/s)

    Retorna:
      ur : velocidad rueda derecha (rad/s)
      ul : velocidad rueda izquierda (rad/s)
    """
    ur = v / r + (omega * L) / (2 * r)
    ul = v / r - (omega * L) / (2 * r)
    return ur, ul


def avoidance_vector(theta):
    """
    Aquí tenemos el cálculo del vector de evasión usando los 16 sonares.

    Idea:
      - Leemos los sonares y, si detectan obstáculo por encima de un umbral,
        generamos una "fuerza" repulsiva en la dirección del sonar.
      - Sumamos todas las repulsiones para obtener (vx, vy) en el mundo.

    Parámetros:
      theta : yaw actual del robot (rad)

    Retorna:
      vx, vy : componentes del vector repulsivo en coordenadas globales
    """
    # Normalizamos las lecturas de sonar (asumiendo máx aprox 4096)
    vals = np.array([s.getValue() / 4096.0 for s in sonars])

    # Tenemos los ángulos relativos de cada sonar alrededor del robot
    angles = np.linspace(-np.pi, np.pi, 16, endpoint=False)

    vx, vy = 0.0, 0.0

    for i in range(16):
        # Tenemos el umbral: solo evitamos si “se siente” obstáculo
        if vals[i] > 0.08:
            # Calculamos una intensidad de repulsión acotada a [0, 1]
            strength = min(1.0, (vals[i] - 0.08) * 4)

            # Transformamos el ángulo del sonar a ángulo global
            ang = theta + angles[i]

            # Restamos en esa dirección: repulsión (alejarse del obstáculo)
            vx -= strength * np.cos(ang)
            vy -= strength * np.sin(ang)

    return vx, vy

# ============================================================
# LOOP PRINCIPAL


x_hist = []
y_hist = []

# ============================================================
# CHECKPOINTS / ERRORES=

# Tenemos el radio para decir “pasó por un waypoint”
R_WP = 0.35

# Guardamos si pasó por cada WP (True/False) y el tiempo en que pasó
wp_passed = [False] * len(way_x)
wp_pass_time = [None] * len(way_x)

# El mínimo de distancia alcanzado hacia cada WP en toda la corrida
wp_min_dist = [float("inf")] * len(way_x)

# Guardamos el error a la spline (respecto al punto de referencia en tiempo real)
spline_err_hist = []

tini = robot.getTime()
TMAX = 40

while robot.step(timestep) != -1:

    # Tenemos el tiempo transcurrido desde el inicio del experimento
    tcurr = robot.getTime() - tini
    if tcurr > TMAX:
        break

    # Leemos la posición y orientación del robot
    pos = gps.getValues()
    theta = imu.getRollPitchYaw()[2]

    x, y = pos[0], pos[1]

    # Guardamos la trayectoria real para luego graficar
    x_hist.append(x)
    y_hist.append(y)

    # ------------------------------------------------------------
    # AQUÍ TENEMOS LA EVALUACIÓN DE WAYPOINTS:
    # - detectamos si el robot entra al radio R_WP
    # - actualizamos distancia mínima a cada WP
    # ------------------------------------------------------------
    for i, (wx, wy) in enumerate(zip(way_x, way_y)):
        d = float(np.hypot(x - wx, y - wy))

        # El mínimo alcanzado a ese waypoint
        if d < wp_min_dist[i]:
            wp_min_dist[i] = d

        # Marcamos “pasó” una sola vez (cuando entra al radio)
        if (not wp_passed[i]) and (d <= R_WP):
            wp_passed[i] = True
            wp_pass_time[i] = tcurr
            print(f"[t={tcurr:6.2f}s] PASÓ por WP[{i+1:02d}]  d={d:.3f}  pos=({x:.3f},{y:.3f})")

    xd, yd = splev(tcurr, tck)

    # Guardamos el error a la spline en ese instante
    spline_err_hist.append(float(np.hypot(x - xd, y - yd)))

    # ------------------------------------------------------------
    # EVASIÓN: calculamos el vector repulsivo
    vx_avoid, vy_avoid = avoidance_vector(theta)

    # Modificamos la referencia de spline agregando evasión (BETA controla cuánto)
    xd_mod = xd + BETA * vx_avoid
    yd_mod = yd + BETA * vy_avoid

    # ------------------------------------------------------------
    # - errp = error de posición hacia (xd_mod, yd_mod)
    # - errh = error de heading (ángulo) hacia el objetivo
    errp = float(np.hypot(x - xd_mod, y - yd_mod))

    ct = np.cos(theta)
    st = np.sin(theta)

    # Calculamos error angular en el marco del robot (forma típica)
    errh = float(np.arctan2(
        ct * (yd_mod - y) - st * (xd_mod - x),
        st * (yd_mod - y) + ct * (xd_mod - x)
    ))

    # Elegimos v proporcional al error de posición, limitado en [0.1, 1.0]
    v = float(np.clip(Kv * errp, 0.1, 1.0))

    # Omega proporcional al error de heading, limitado en [-3, 3]
    omega = float(np.clip(Kh * errh, -3, 3))

    # Reducimos velocidad si el obstáculo cercano
    if np.hypot(vx_avoid, vy_avoid) > 0.5:
        v *= 0.6

    # Convertimos (v, omega) a velocidades de rueda
    ur, ul = vel2wheel(v, omega)

    # Limitamos velocidades máximas de motor
    maxVel = 12.3
    ur = float(np.clip(ur, -maxVel, maxVel))
    ul = float(np.clip(ul, -maxVel, maxVel))

    left.setVelocity(ul)
    right.setVelocity(ur)

left.setVelocity(0)
right.setVelocity(0)

# ============================================================
# RESULTADOS

total = len(way_x)
passed_count = sum(wp_passed)
missing = [i for i, ok in enumerate(wp_passed) if not ok]

print("\n========== REPORTE ==========")
print(f"Waypoints pasados: {passed_count}/{total}")

if missing:
    print("No pudo pasar por estos waypoints:")
    for i0 in missing:
        print(f"  WP[{i0+1:02d}]  (min_d={wp_min_dist[i0]:.3f} > R_WP={R_WP:.2f})")
else:
    print("Pasó por TODOS los waypoints.")

print("\nDistancia mínima a cada waypoint:")
for i, dmin in enumerate(wp_min_dist):
    status = "OK" if wp_passed[i] else "NO"
    tpass = "-" if wp_pass_time[i] is None else f"{wp_pass_time[i]:.2f}s"
    print(f"  WP[{i+1:02d}]  min_d={dmin:.3f}  passed={status}  t={tpass}")

# Tenemos un resumen estadístico del error a waypoints (mínimas distancias)
wp_min_arr = np.array(wp_min_dist, dtype=float)
print("\nError a waypoints (min distancia alcanzada por WP):")
print(f"  mean(min_d) = {wp_min_arr.mean():.3f}")
print(f"  max(min_d)  = {wp_min_arr.max():.3f}")
print(f"  min(min_d)  = {wp_min_arr.min():.3f}")

# Tenemos el resumen del error a spline
if len(spline_err_hist) > 0:
    se = np.array(spline_err_hist, dtype=float)
    print("\nError a spline (vs punto de spline en el tiempo t):")
    print(f"  mean(err) = {se.mean():.3f}")
    print(f"  max(err)  = {se.max():.3f}")
print("=============================\n")

tt = np.linspace(0, TMAX, 200)
xs, ys = splev(tt, tck)

plt.figure()
plt.plot(x_hist, y_hist, 'b', label="Robot")
plt.plot(xs, ys, '--g', label="Spline")

# Aquí marcamos el inicio y los waypoints
plt.plot([x0], [y0], '*k', markersize=12, label="Inicio")
plt.plot(way_x, way_y, 'or', label="Waypoints")

plt.axis("equal")
plt.legend()
plt.title("Spline + evasión con ultrasónicos (con reporte de waypoints/errores)")
plt.show()