<div align="center">

# Integración de Robot Manipulador en un Sistema Distribuido con ROS

**Trabajo Fin de Grado · Ingeniería Informática · Universidad de Granada · 2024**

![ROS](https://img.shields.io/badge/ROS-Melodic-22314E?logo=ros&logoColor=white)
![MoveIt](https://img.shields.io/badge/MoveIt-planificación-3B7EA1)
![Gazebo](https://img.shields.io/badge/Gazebo-simulación-F58113)
![Python](https://img.shields.io/badge/Python-scripts-3776AB?logo=python&logoColor=white)
![Stäubli](https://img.shields.io/badge/Stäubli-TX--90%20·%20TX2--90-FFB300)

<img src="docs/img/robot-real.jpg" width="420" alt="Brazo robótico Stäubli TX2-90 en el laboratorio">

📄 [Memoria completa (PDF)](TFG.pdf)

</div>

---

## 📌 Resumen

Sistema de control para operar un **brazo robótico industrial Stäubli de forma remota a través de ROS**, desarrollado primero en simulación y validado después con el robot físico.

El trabajo se enmarca en el contexto de **IFMIF-DONES**, una instalación de investigación para la energía de fusión en Granada, donde la manipulación remota es imprescindible porque la radiación impide la intervención humana directa.

### Objetivos

| | Objetivo | Resultado |
| --- | --- | --- |
| **OE1** | Comunicar el brazo robótico con ROS para controlarlo de forma remota | ✅ |
| **OE2** | Simular el brazo en un entorno virtual (Gazebo + RViz) | ✅ |
| **OE3** | Planificar trayectorias seguras y sin colisiones con MoveIt | ✅ |
| **OE4** | Validar el sistema con el robot físico y comparar con la simulación | ✅ |
| **OE5** | Publicar y documentar el código en abierto | ✅ |

## 🔧 Qué he hecho

- **Paquetes de configuración de MoveIt** para el TX-90 (simulación) y el TX2-90 (robot real): matriz de colisiones, grupo de planificación, cinemática KDL y controladores `FollowJointTrajectory`.
- **Simulación en Gazebo** del TX-90 integrada con MoveIt en RViz, para probar trayectorias sin riesgo para el hardware.
- **Conexión con el robot real** a través del controlador Stäubli CS9 usando `staubli_val3_driver`.
- **Scripts en Python** que planifican trayectorias cartesianas por puntos de paso, ajustan velocidad y aceleración para el hardware real y miden tiempos y longitud de la trayectoria.
- **Comparativa de planificadores** de OMPL ejecutando la misma tarea 10 veces con cada uno.

<div align="center">
<img src="docs/img/simulacion-rviz-gazebo.jpg" width="700" alt="Planificación en RViz (izquierda) y ejecución en Gazebo (derecha)">
<br><sub>Planificación con MoveIt en RViz (izquierda) y ejecución en Gazebo (derecha)</sub>
</div>

## 🧪 Pruebas y resultados

### Simulación

El brazo recorre una serie de posiciones y orientaciones definidas en el script y llega al objetivo con éxito.
🎬 [Vídeo de la ejecución en simulación](https://drive.google.com/file/d/1_sdxb-2qSfYwE0I74a8upIVyYVSpTUe3/view?usp=sharing)

### Prueba de precisión con el robot real

Con un rotulador como efector final, el **Stäubli TX2-90** dibujó un cuadrado de 10 cm de lado en dos ejecuciones independientes. Los dos cuadrados salieron completos, con lados de unos 10 cm y ángulos prácticamente rectos. Se observó una ligera vibración durante el trazado, que queda como línea de mejora.

<div align="center">
<img src="docs/img/dibujando-cuadrado.jpg" height="320" alt="El robot dibujando el cuadrado">
<img src="docs/img/resultado-cuadrados.jpg" height="320" alt="Cuadrados dibujados en las dos ejecuciones">
</div>

🎬 Vídeos: [Test 1](https://drive.google.com/file/d/1KGRB4F_AUkDJ6qZb_lW5haYQFWR1Ux_4/view?usp=sharing) · [Test 2](https://drive.google.com/file/d/1KITg0rt7IoIl2kT_aM7KXF7utZbbH2TY/view?usp=sharing)

### Comparativa de algoritmos de planificación

Media de 10 ejecuciones de la misma trayectoria en simulación. La longitud se mide en el espacio de articulaciones: cuanto menor, menos movimiento de las juntas.

| Métrica | RRTConnect | RRTStar | LazyPRM | BKPIECE | SPARS |
| --- | ---: | ---: | ---: | ---: | ---: |
| Longitud de la trayectoria | 20.86 | 23.62 | 24.86 | 22.65 | **19.32** |
| Tiempo de ejecución (s) | 9.20 | 9.10 | 9.08 | **8.92** | 9.16 |
| Tiempo de cálculo (s) | 0.061 | 0.067 | 0.073 | **0.058** | 0.060 |

**Conclusión:** BKPIECE ofrece el mejor equilibrio entre rapidez de cálculo, tiempo de ejecución y estabilidad. SPARS consigue la trayectoria más corta, pero es algo más lento.

## 📁 Estructura del repositorio

```
TFG/
├── TFG.pdf                         Memoria del trabajo
├── staubli_experimental/
│   ├── staubli_tx90_gazebo/        Modelo del TX-90 para Gazebo
│   ├── staubli_tx90_support/       URDF y configuración del TX-90
│   ├── staubli_tx90_moveit_config/ MoveIt para el TX-90 + scripts de movimiento
│   ├── staubli_tx2_90_support/     URDF y configuración del TX2-90
│   └── staubli_tx2_90_moveit_config/ MoveIt para el TX2-90 (robot real)
└── staubli_val3_driver/            Driver para el controlador Stäubli CS9
```

## 🚀 Puesta en marcha

**Requisitos:** Ubuntu 18.04 con **ROS Melodic**, MoveIt y Gazebo.

```bash
# 1. Crear el workspace
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src

# 2. Clonar el repositorio
git clone https://github.com/juanantms/TFG.git

# 3. Compilar y cargar el entorno
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### Simulación

```bash
# Solo MoveIt en RViz
roslaunch staubli_tx90_moveit_config demo.launch

# MoveIt en RViz + Gazebo
roslaunch staubli_tx90_moveit_config demo_gazebo.launch
```

Con la simulación en marcha, en otra terminal:

```bash
rosrun staubli_tx90_moveit_config move_robot_waypoints.py
```

El script recorre varios puntos de paso y muestra en la terminal el tiempo de cálculo, el número de puntos y la longitud de la trayectoria.

### Robot real

La conexión con el controlador CS9 sigue la [guía de `staubli_val3_driver`](https://github.com/ros-industrial/staubli_val3_driver/blob/master/staubli_val3_driver/README.md). Con el driver conectado:

```bash
rosrun staubli_tx2_90_moveit_config move_robot_real.py
```

> ⚠️ Con el robot real, comprueba siempre el espacio de trabajo y mantén la parada de emergencia a mano. Los scripts para el robot real limitan la velocidad y la aceleración.

## 🙌 Créditos

- Dirigido por **Francisco Barranco Expósito**, Departamento de Ingeniería de Computadores, Automática y Robótica (UGR).
- Basado en los paquetes de [ROS-Industrial](https://github.com/ros-industrial): [`staubli_experimental`](https://github.com/ros-industrial/staubli_experimental) y [`staubli_val3_driver`](https://github.com/ros-industrial/staubli_val3_driver), que mantienen sus licencias originales.
