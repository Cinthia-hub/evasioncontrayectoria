# Descripción del Proyecto

El presente proyecto consiste en la implementación de un sistema de navegación autónoma para un robot móvil diferencial Pioneer P3-DX dentro del simulador Webots.

El objetivo principal es que el robot recorra una trayectoria suave generada mediante curvas spline que atraviese diez puntos de referencia (waypoints) definidos aleatoriamente dentro del entorno de simulación. De manera simultánea, el robot debe ser capaz de detectar y evitar obstáculos utilizando sus sensores ultrasónicos, minimizando las desviaciones respecto a la trayectoria planeada.

---

# Características del Entorno de Simulación

El escenario desarrollado en Webots cumple con los siguientes requisitos:

* Área de desplazamiento de **15 × 15 m²**.
* Inclusión de un robot **Pioneer P3-DX**.
* Cuatro o más obstáculos distribuidos dentro del escenario.
* Obstáculos con contornos arbitrarios y altura de **1.5 m**.
* Muros perimetrales de **1.5 m** de altura para evitar la salida del robot del área de simulación.

---

# Objetivos

## Objetivo General

Desarrollar un sistema de navegación autónoma capaz de seguir una trayectoria generada mediante splines mientras evita obstáculos utilizando información de sensores ultrasónicos.

## Objetivos Específicos

1. Generar diez waypoints aleatorios dentro del entorno.
2. Construir una trayectoria suave mediante interpolación spline.
3. Implementar un controlador cinemático para seguimiento de trayectoria.
4. Utilizar los sensores ultrasónicos del Pioneer P3-DX para detectar obstáculos.
5. Generar maniobras de evasión que permitan evitar colisiones.
6. Evaluar el desempeño mediante métricas de error y cumplimiento de waypoints.

---

# Herramientas Utilizadas

## Software

* Webots
* Python 3

## Bibliotecas

* NumPy
* Matplotlib
* SciPy
* Random
* Time

---

# Metodología

## 1. Generación de Waypoints

Al inicio de la simulación se generan diez puntos aleatorios dentro del área de trabajo.

```python
way_x = [random.uniform(-S, S) for _ in range(10)]
way_y = [random.uniform(-S, S) for _ in range(10)]
```

La posición inicial del robot se utiliza como primer punto de la trayectoria.

---

## 2. Construcción de la Trayectoria

Los waypoints son conectados mediante una curva spline utilizando las funciones `splprep()` y `splev()` de SciPy.

Esta estrategia permite generar una trayectoria continua y suave, evitando cambios bruscos de dirección.

```python
tck, _ = splprep([px, py], u=t, s=0.5)
```

---

## 3. Seguimiento de Trayectoria

Se implementa un controlador proporcional basado en:

* Error de posición.
* Error de orientación (heading).

Las ganancias utilizadas son:

```python
Kv = 2.0
Kh = 5.5
```

Donde:

* Kv controla la velocidad de avance.
* Kh controla la corrección angular.

---

## 4. Evasión de Obstáculos

El robot utiliza los 16 sensores ultrasónicos disponibles.

Para cada sensor:

1. Se obtiene la lectura normalizada.
2. Si la lectura supera un umbral, se genera una fuerza repulsiva.
3. Las fuerzas de todos los sensores se suman para construir un vector global de evasión.

```python
vx_avoid, vy_avoid = avoidance_vector(theta)
```

Posteriormente dicho vector modifica temporalmente la referencia de la spline:

```python
xd_mod = xd + BETA * vx_avoid
yd_mod = yd + BETA * vy_avoid
```

donde:

```python
BETA = 0.85
```

controla la influencia de la evasión sobre la trayectoria deseada.

---

## 5. Control de Movimiento

El robot utiliza un modelo cinemático diferencial.

Las velocidades lineal y angular se convierten a velocidades de rueda mediante:

```python
ur = v / r + (omega * L) / (2 * r)
ul = v / r - (omega * L) / (2 * r)
```

donde:

* r = radio de rueda.
* L = distancia entre ruedas.

---

# Evaluación del Desempeño

Durante la simulación se registran las siguientes métricas:

## Cumplimiento de Waypoints

Se considera que un waypoint ha sido alcanzado cuando el robot entra dentro de un radio de:

```python
R_WP = 0.35 m
```

Para cada waypoint se almacena:

* Distancia mínima alcanzada.
* Tiempo de paso.
* Estado de cumplimiento.

---

## Error respecto a la Spline

Se calcula continuamente la distancia entre:

* Posición real del robot.
* Punto de referencia de la spline en el instante correspondiente.

Posteriormente se reportan:

* Error promedio.
* Error máximo.

---

# Ejecución

1. Abrir el proyecto en Webots.
2. Cargar el mundo correspondiente.
3. Asociar el controlador Python al robot Pioneer P3-DX.
4. Ejecutar la simulación.
5. Observar en consola el reporte de desempeño y la gráfica final.
