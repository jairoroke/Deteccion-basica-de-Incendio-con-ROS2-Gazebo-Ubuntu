# Detección básica de incendio con ROS 2 y Gazebo en Ubuntu

Simulación de un cuadricóptero que busca un incendio forestal, lo detecta con una red YOLO26
sobre su cámara y lo orbita. Ubuntu 24.04, ROS 2 Jazzy y Gazebo Harmonic.

Cadena completa: imagen de la cámara → detección (YOLO26: `fuego`, `humo`) → estimación del foco
→ referencia → control (PD o super-twisting adaptativo con discretización implícita).

**¿Entrenaste tu propio modelo YOLO (`.pt`)?** Sigue el
[manual paso a paso](docs/manual_ros2/README.md) ([PDF](docs/manual_ros2/Manual_detector_YOLO_ROS2_Gazebo.pdf)):
continúa el manual de entrenamiento desde el paso 7, con capturas reales de la simulación en cada
paso, y enseña a usar ROS 2 con seis prácticas mientras el dron vuela (nodos y tópicos, `ros2 bag`,
parámetros en vivo, `ros2 topic pub` y un nodo propio). Hay una versión corta en el
[tutorial](docs/tutorial_modelo_yolo.md).

## Así funciona

El Tarot 650 Pro (vehículo por omisión) busca el incendio, YOLO26 detecta el humo y el fuego en
su cámara (recuadro arriba a la derecha) y el dron orbita el foco. Vista de Gazebo siguiendo al
dron, a 4 veces la velocidad:

![Demostración: el Tarot 650 Pro busca, detecta el fuego y el humo con YOLO26 y orbita el foco](docs/demo_busqueda_yolo.gif)

Video completo, al doble de velocidad: [docs/demo_busqueda_yolo.mp4](docs/demo_busqueda_yolo.mp4)

| Patrulla a 15 m | Aproximación | Órbita sobre el foco |
|---|---|---|
| ![Patrulla](docs/gazebo_patrulla.jpg) | ![Aproximación](docs/gazebo_aproximacion.jpg) | ![Órbita](docs/gazebo_orbita.jpg) |

Cámara del dron durante la aproximación: YOLO26 encuadra el humo (0.93) y el fuego (0.96); los
árboles no se marcan. El objetivo (el fuego) lleva esquinas gruesas y una línea desde el centro:

![Detección de YOLO](docs/yolo_deteccion.png)

Imágenes y video grabados con el launch completo (`mundo:=incendio controlador:=sta
mision:=busqueda`). YOLO corrió en CPU y con la interfaz de Gazebo compitiendo por el procesador,
de ahí los tiempos de inferencia altos que se ven en la cámara; con una GPU (RTX 5060 Ti) tarda
unos 16 ms por imagen.

## Contenido

- `src/cuadrirotor_sim`: mundos (`incendio`, `bosque`), vehículos (Tarot 650 Pro, Tarot Ironman 650
  y cuadrirotor genérico), controladores PD y STA, detector YOLO (`yolo/incendio_yolo26n.pt`),
  planificador de búsqueda, viento y launch.
- `src/cuadrirotor_gz_plugins`: sistemas de Gazebo (`FuerzaViento`, `ComandosMotores`).
- `docs/manual_ros2/`: manual paso a paso con capturas y prácticas de ROS 2 (también en PDF).
- `docs/tutorial_modelo_yolo.md`: tutorial para usar un modelo YOLO propio en la simulación.

## Instalar

1. ROS 2 Jazzy y Gazebo Harmonic (`ros-jazzy-desktop`, `ros-jazzy-ros-gz`), más
   `ros-jazzy-actuator-msgs ros-jazzy-vision-msgs`.
2. Clonar y compilar:

       git clone https://github.com/jairoroke/Deteccion-basica-de-Incendio-con-ROS2-Gazebo-Ubuntu.git ~/ros2_ws
       cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

3. Entorno de YOLO (con `--system-site-packages` para ver ROS 2):

       sudo apt install python3-venv
       python3 -m venv --system-site-packages ~/.venvs/yolo
       ~/.venvs/yolo/bin/pip install ultralytics "numpy<2" "opencv-python<4.12" "setuptools<80"

4. En WSL2 con GPU NVIDIA, agrega a `~/.bashrc` (si no, Gazebo renderiza en la CPU):

       export GALLIUM_DRIVER=d3d12
       export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA

## Ejecutar

Búsqueda del incendio con el Tarot 650 Pro (vehículo por omisión) en el mundo `incendio` (el
panel "Detección YOLO" muestra las cajas de fuego y humo):

    ros2 launch cuadrirotor_sim simulacion.launch.py mundo:=incendio controlador:=sta mision:=busqueda

Otras:

    ros2 launch cuadrirotor_sim simulacion.launch.py                                   # Tarot 650 Pro, hover a 3 m
    ros2 launch cuadrirotor_sim simulacion.launch.py controlador:=sta mision:=orbita viento:=true
    ros2 launch cuadrirotor_sim simulacion.launch.py vehiculo:=tarot650 mundo:=bosque controlador:=sta mision:=busqueda
    ros2 launch cuadrirotor_sim simulacion.launch.py vehiculo:=cuadrirotor            # cuadrirrotor genérico

Argumentos: `mundo` (incendio|bosque), `vehiculo` (tarot650pro|tarot650|cuadrirotor; por omisión
`tarot650pro`), `controlador` (pd|sta|ardupilot|ninguno), `mision` (hover|orbita|busqueda), `yolo`
(auto|true|false), `modelo_yolo` (ruta completa a otro `.pt`), `confianza_yolo` (por omisión
0.35), `viento`, `gui`, `csv`. `controlador:=ardupilot` requiere ArduCopter SITL en
`~/ardupilot` y el plugin `ardupilot_gazebo` (ver [Con ArduPilot SITL](#con-ardupilot-sitl)).

La vista de Gazebo arranca mirando al incendio. Para que siga al dron desde atrás, con la
simulación corriendo, en otra terminal (desde `src/cuadrirotor_sim`):

    ~/.venvs/yolo/bin/python scripts/seguir_dron.py

## Con ArduPilot SITL

La búsqueda (o la órbita) pilotada por ArduCopter 4.7.2 SITL en lugar de los controladores de ROS 2:

    ros2 launch cuadrirotor_sim simulacion.launch.py mundo:=incendio controlador:=ardupilot mision:=busqueda

![Ventanas de ArduPilot: terminal y consola de MAVProxy, terminal de ArduCopter, Gazebo con la detección de YOLO26 y el mapa con la ruta y el foco](docs/ardupilot_ventanas.jpg)

Con la interfaz se abren y se acomodan solas (`ventanas_sitl.py`) las ventanas del SITL:

- **Terminal de MAVProxy** (arriba a la izquierda): su prompt acepta comandos, p. ej. `mode RTL`,
  `mode LAND`, `arm throttle`.
- **Consola de MAVProxy**: modo, armado, GPS, batería y mensajes de ArduPilot.
- **Terminal de ArduCopter** (abajo a la izquierda): la salida del SITL.
- **Gazebo** con el panel "Detección YOLO".
- **Mapa de MAVProxy**: la ruta de patrulla (cian), la trayectoria recorrida (magenta) y el
  incendio con sus coordenadas (círculo rojo), que dibuja el módulo `mavproxy_trayectoria.py`. Al
  llegar la ruta, el mapa se centra en ella. En su prompt: `trayectoria borrar`,
  `trayectoria ocultar`, `trayectoria mostrar`.

Cada ventana, durante la órbita sobre el foco:

| Terminal de MAVProxy | Consola de MAVProxy |
|---|---|
| ![Terminal de MAVProxy con el prompt GUIDED>](docs/ardupilot_terminal_mavproxy.png) | ![Consola de MAVProxy: GUIDED, armado, GPS y mensajes de ArduPilot](docs/ardupilot_consola.png) |

| Mapa de MAVProxy | Gazebo con la detección de YOLO26 |
|---|---|
| ![Mapa de MAVProxy: home, trayectoria recorrida y el incendio con sus coordenadas](docs/ardupilot_mapa.jpg) | ![Gazebo: el Tarot 650 Pro orbita el fuego; el panel encuadra el fuego](docs/ardupilot_gazebo.jpg) |

Terminal de ArduCopter (salida del SITL):

![Terminal de ArduCopter](docs/ardupilot_terminal_arducopter.png)

Cómo funciona: `mision_ardupilot` espera al EKF, arma en GUIDED, despega y manda por MAVLink la
misma referencia que a los controladores de ROS 2; con `mision:=busqueda`, despega a 5 m y después
reenvía las consignas de `busqueda_incendio`. El *home* del SITL es el origen del mundo
(`geo.ORIGEN`), así que su GPS y el del mapa coinciden con las coordenadas del foco. Los parámetros
de ArduCopter de cada vehículo están en `config/ardupilot/<vehiculo>.parm`.

Requisitos: ArduCopter SITL compilado en `~/ardupilot` (o `ARDUPILOT_DIR`), el entorno
`~/venv-ardupilot` (o `ARDUPILOT_VENV`) con `MAVProxy`, `pymavlink` y `python-xlib`, y `xterm`
(`sudo apt install xterm`). El plugin `ardupilot_gazebo` se compila en el workspace:

    git clone https://github.com/ArduPilot/ardupilot_gazebo.git ~/ros2_ws/src/ardupilot_gazebo

Verificado con el Tarot 650 Pro: en la órbita, error RMS de 10.9 cm (sin viento); en la búsqueda
del mundo `incendio`, foco (8.0, 5.0) al iniciar el descenso, frente al real (8, 5). Las capturas
son de una pantalla de 2560x1440, con el mapa satelital de Google (`MAP_SERVICE=GoogleSat`).

## Detección con YOLO26

El detector (`detector_yolo`) corre en **todas las misiones** cuando está instalado el entorno de
YOLO (`yolo:=auto`, por omisión; `yolo:=false` lo apaga). En el panel "Detección YOLO" de Gazebo
cada objeto queda encuadrado y etiquetado con su clase y confianza (`fuego` en naranja, `humo` en
celeste). El objetivo, el fuego más confiable o, si no hay, el humo, se marca con esquinas gruesas y
una línea desde el centro de la imagen. Usa la GPU si PyTorch tiene CUDA y, si no, la CPU
(`dispositivo:=auto`). Los umbrales de confianza se ajustan con los parámetros `confianza`,
`confianza_fuego` y `confianza_humo` del nodo, también con la simulación corriendo:
`ros2 param set /detector_yolo confianza 0.6` (y `ros2 param set /busqueda_incendio confianza 0.6`
para el umbral con que las detecciones guían al dron).

El modelo (`yolo/incendio_yolo26n.pt`) se ajustó también con imágenes del mundo `incendio`: el
anterior, entrenado solo en `bosque`, tomaba por fuego los árboles simples de ese mundo. Evaluación
con imágenes nuevas (umbral 0.35, cámara con la óptica de la del dron, de 4 a 70 m del foco):

| | Modelo anterior | Modelo actual |
|---|---|---|
| `incendio`: imágenes con fuego visible en las que se detecta | 100 % | 100 % |
| `incendio`: vistas sin fuego (árboles) con un falso `fuego` | 92 de 200 | 0 de 200 |
| `bosque`: imágenes con humo visible en las que se detecta | 92.7 % | 100 % |
| `bosque`: precisión del humo | 0.84 | 0.93 |

Para reentrenarlo: generar imágenes de cada mundo con `scripts/capturar_dataset.py` (`--mundo
incendio` o `bosque`) y ajustar desde el modelo actual con `scripts/entrenar_yolo.py
<dataset_incendio> <dataset_bosque> --desde yolo/incendio_yolo26n.pt --epocas 10 --congelar 10 --lr0
0.001` (así se obtuvo el actual: 1200 imágenes de `incendio` y 800 de `bosque`, 40 min en CPU).

Para usar otro modelo, revísalo primero con `scripts/probar_modelo.py` (comprueba que cargue, que
sus clases se llamen `fuego` y `humo`, y cómo detecta en `yolo/imagenes_prueba/`; con
`--renombrar fire=fuego smoke=humo` corrige los nombres) y lánzalo con
`modelo_yolo:=/ruta/completa/modelo.pt`. La búsqueda solo usa las detecciones con confianza de
al menos 0.45 (`busqueda_incendio.confianza` en `config/parametros.yaml`). Detalles en el
[tutorial](docs/tutorial_modelo_yolo.md).

Para reentrenar con imágenes de la cámara del dron en vuelo (y etiquetarlas, por ejemplo, en
Roboflow), `scripts/grabar_camara.py` guarda una imagen de `/cuadrirotor/camara` cada `--periodo`
segundos de tiempo simulado mientras corre la simulación:

    ~/.venvs/yolo/bin/python scripts/grabar_camara.py --salida ~/imagenes_dron --periodo 2

## Vehículos

![Tarot 650 Pro en Gazebo: gimbal con cámara al frente y batería bajo las placas](docs/tarot650pro.png)

| `vehiculo` | Qué es | Masa |
|---|---|---|
| `tarot650pro` (por omisión) | Armazón Tarot Ironman 650 con motores Tarot 4114/320KV a 6S, hélices 1555, batería 6S 8000 mAh y gimbal T4-3D con cámara | 2.74 kg |
| `tarot650` | Tarot Ironman 650 con motores T-Motor MN3508 y hélices de 15" | 2.2 kg |
| `cuadrirotor` | Cuadrirrotor genérico en "+" (cuerpo azul) | 1.5 kg |

Los dos Tarot usan las mallas del CAD del Ironman 650; el 650 Pro agrega la batería y el gimbal
bajo las placas, y su cámara va en el gimbal. Su masa, centro de masa e inercia salen de un
presupuesto de piezas (`PIEZAS_TAROT650PRO` en `scripts/generar_modelo.py`) con los datos del
fabricante para el armazón, los motores y el gimbal; el resto son valores típicos supuestos. Los
modelos y `config/vehiculo_<vehiculo>.yaml` se generan con `python3 scripts/generar_modelo.py`.

Verificado en Gazebo Harmonic con las leyes de control de `controlador_pd` y `controlador_sta`
(STA implícito, Ts = 5 ms) sobre gz-transport, sin ROS: el tarot650pro, en el mundo `incendio` y en
la órbita de 4 m alrededor del foco, sigue la referencia con error RMS de 0.013 m con PD y 0.041 m
con STA; con viento, 0.095 m con PD y 0.047 m con STA (el tarot650: 0.119 m y 0.048 m).

## Cómo encuentra el foco

El dron sale lejos del foco, patrulla a 15 m y, al ver humo, se dirige hacia él. Cada detección
de llamas da un rayo de cámara que se corta con el plano a 1.1 m; la mediana de esos cortes es el
foco. Una vez estimado, se descartan los cortes a más de 4 m. Tampoco se usan las cajas
recortadas por el borde de la imagen: al acercarse a 15 m de altura las llamas salen por abajo
del cuadro, el centro de la caja sube y el corte se iría más allá del foco (antes la estimación se
corría así hasta 1.2 m). Luego baja y orbita el foco.

Verificado con el launch completo de ROS 2 (Tarot 650 Pro, mundo `incendio`, `controlador:=sta`,
YOLO en CPU): foco estimado (7.9, 4.9) al iniciar el descenso, frente al real (8, 5).

## Un nodo propio

`scripts/alerta_incendio.py` es un nodo de ejemplo para aprender ROS 2 con la simulación: se
suscribe a `/cuadrirotor/detecciones` y `/cuadrirotor/odometria`, y publica en `/alerta_incendio`
dónde estaba el dron cuando la red vio fuego. Con la simulación corriendo, en otra terminal:

    cd src/cuadrirotor_sim && python3 scripts/alerta_incendio.py --ros-args -p confianza:=0.8

Para graficar un vuelo (altura en el tiempo y ruta vista desde arriba, con el foco real y el
estimado), se graba con `ros2 bag` y se lee después, sin simulación:

    ros2 bag record -o vuelo1 --topics /cuadrirotor/odometria /cuadrirotor/foco_estimado
    ~/.venvs/yolo/bin/python scripts/graficar_vuelo.py vuelo1

## Pruebas

    cd src/cuadrirotor_sim && python3 -m pytest -q test/

Al cerrar con Ctrl+C, el launch termina también el `gz sim` y, si lo hay, ArduCopter y MAVProxy.

Autor: Dr. Jairo Olguín Roque (FES Acatlán, UNAM).
