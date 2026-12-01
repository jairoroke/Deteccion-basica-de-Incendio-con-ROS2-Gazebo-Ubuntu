# Manual: detector YOLO del dron en ROS 2 y Gazebo

Dr. Jairo Olguín Roque (FES Acatlán, UNAM) · diciembre de 2026 · [Versión en PDF](Manual_detector_YOLO_ROS2_Gazebo.pdf)

Este manual continúa el «Manual de entrenamiento de un detector YOLO para dron» desde el paso 7, con tu `best.pt` ya entrenado. Allá la red se probaba con la webcam (paso 7) y con el receptor FPV del dron (paso 8); aquí se prueba con la cámara de un dron simulado: un Tarot 650 Pro en Gazebo, controlado con ROS 2, que usa tu red para encontrar un incendio, bajar y orbitarlo. Todo se hace con el repositorio [Deteccion-basica-de-Incendio-con-ROS2-Gazebo-Ubuntu](https://github.com/jairoroke/Deteccion-basica-de-Incendio-con-ROS2-Gazebo-Ubuntu).

En el camino aprendes a usar ROS 2: seis prácticas con la simulación corriendo, de explorar nodos y tópicos a escribir tu propio nodo (sección «Cómo aprender ROS 2 con este manual»).

**Contenido**

- [Cómo funcionan ROS 2 y Gazebo en este proyecto](#cómo-funcionan-ros-2-y-gazebo-en-este-proyecto)
- [Cómo aprender ROS 2 con este manual](#cómo-aprender-ros-2-con-este-manual)
- [Paso 7. Preparar la computadora](#paso-7-preparar-la-computadora)
- [Paso 8. Probar el modelo con imágenes del dron simulado](#paso-8-probar-el-modelo-con-imágenes-del-dron-simulado)
- [Paso 9. Conectar tu modelo a la cámara del dron en Gazebo](#paso-9-conectar-tu-modelo-a-la-cámara-del-dron-en-gazebo)
    - [Práctica de ROS 2 · 1. El launch y sus argumentos](#práctica-de-ros-2--1-el-launch-y-sus-argumentos)
- [Paso 10. Comprobar con las herramientas de ROS 2](#paso-10-comprobar-con-las-herramientas-de-ros-2)
    - [Práctica de ROS 2 · 2. Explorar el grafo](#práctica-de-ros-2--2-explorar-el-grafo)
- [Paso 11. La misión de búsqueda: tu red en vuelo](#paso-11-la-misión-de-búsqueda-tu-red-en-vuelo)
    - [Práctica de ROS 2 · 3. Seguir, grabar y reproducir la misión](#práctica-de-ros-2--3-seguir-grabar-y-reproducir-la-misión)
- [Paso 12. Ajustar los umbrales de confianza](#paso-12-ajustar-los-umbrales-de-confianza)
    - [Práctica de ROS 2 · 4. Parámetros en vivo](#práctica-de-ros-2--4-parámetros-en-vivo)
- [Paso 13. Práctica de ROS 2 · 5. Publicar en un tópico: un empujón de viento](#paso-13-práctica-de-ros-2--5-publicar-en-un-tópico-un-empujón-de-viento)
- [Paso 14. Práctica de ROS 2 · 6. Escribe tu propio nodo](#paso-14-práctica-de-ros-2--6-escribe-tu-propio-nodo)
- [Si detecta mal: reentrenar con imágenes del simulador](#si-detecta-mal-reentrenar-con-imágenes-del-simulador)
- [Problemas comunes](#problemas-comunes)
- [Qué cambia respecto a los pasos 7 y 8 del manual de entrenamiento](#qué-cambia-respecto-a-los-pasos-7-y-8-del-manual-de-entrenamiento)
- [Archivos del repositorio y fuentes](#archivos-del-repositorio-y-fuentes)

El mundo simulado tiene fuego y humo, así que tu red debe tener las clases **fuego** y **humo**. Si entrenaste otras (por ejemplo «rescatista» y «víctima», el ejemplo del video), el detector las dibuja, pero en Gazebo no hay personas que detectar y el dron no las usa para moverse.

| Elemento | Para qué sirve | Nota |
| --- | --- | --- |
| Computadora con Ubuntu 24.04 (o Windows 11 con WSL2) | Correr ROS 2 Jazzy y Gazebo Harmonic | Funciona sin GPU, más lento; con una NVIDIA, Gazebo y la red van más fluidos |
| Tu `best.pt` (pasos 1 a 6) | La red que detecta fuego y humo | El paso 8 revisa que sirva antes de abrir Gazebo |
| El repositorio | Simulación, nodos de ROS 2 y archivo de lanzamiento | Se clona y compila en el paso 7 |
| Entorno de Python `~/.venvs/yolo` | Ultralytics, para cargar tu red dentro de ROS 2 | Se crea en el paso 7; cumple la función del `pip install ultralytics opencv-python` del paso 7 anterior |

Cada paso trae los comandos tal como se escriben en la terminal de Ubuntu y lo que debes ver al ejecutarlos. Escribe cada bloque completo, uno a la vez.

Las figuras son capturas de una prueba real, hecha como la hará un alumno en una computadora sin GPU. En la tuya cambian la hora, los tiempos y el nombre de usuario (en las figuras, `alumno`).

## Cómo funcionan ROS 2 y Gazebo en este proyecto

Gazebo simula el dron y su cámara; ROS 2 conecta programas pequeños, los nodos, que se pasan datos por canales con nombre, los tópicos. Tu red vive en uno de esos nodos: `detector_yolo`.

En el manual anterior, `deteccion_tiempo_real.py` hacía todo en un solo programa: abrir la cámara, detectar y dibujar. Aquí esas tareas están repartidas: Gazebo es la cámara, el puente la lleva a ROS 2, `detector_yolo` detecta y dibuja, y otros nodos usan las detecciones para volar.

| Concepto | Qué es | En este proyecto |
| --- | --- | --- |
| Nodo | Un programa que hace una sola tarea | `detector_yolo` detecta; `controlador_sta` mueve los motores |
| Tópico | Un canal con nombre: quien **publica** escribe en él y quien está **suscrito** lo recibe | `/cuadrirotor/camara` lleva las imágenes de la cámara |
| Mensaje | El tipo de dato de un tópico, con campos fijos | `sensor_msgs/Image` (una imagen), `vision_msgs/Detection2DArray` (una lista de cajas) |
| Parámetro | Un valor de configuración que un nodo lee al arrancar | `confianza` del detector, como `CONFIANZA = 0.4` en el manual anterior |
| Launch | Un archivo que arranca Gazebo, el puente y los nodos con un solo comando | `launch/simulacion.launch.py` |
| Paquete | Una carpeta con nodos, launch, modelos y configuración que se instala junta | `cuadrirotor_sim` y `cuadrirotor_gz_plugins` |
| Workspace | La carpeta donde se compilan los paquetes: `src/`, `build/`, `install/` | `~/ros2_ws` |

Gazebo tiene sus propios tópicos, distintos de los de ROS 2. El nodo `ros_gz_bridge` (el puente) los traduce; qué cruza y en qué sentido está en `config/puente.yaml`:

| Tópico de ROS 2 | Sentido | Qué lleva |
| --- | --- | --- |
| `/clock` | Gazebo → ROS 2 | El reloj de la simulación |
| `/cuadrirotor/camara` | Gazebo → ROS 2 | La imagen de la cámara del dron: 640 x 480 píxeles, 15 por segundo |
| `/cuadrirotor/odometria` | Gazebo → ROS 2 | Posición, orientación y velocidad del dron |
| `/cuadrirotor/imu` | Gazebo → ROS 2 | Acelerómetro y giróscopo |
| `/cuadrirotor/motores` | ROS 2 → Gazebo | La velocidad de cada uno de los 4 rotores |
| `/cuadrirotor/camara_yolo` | ROS 2 → Gazebo | La imagen con las cajas de tu red, para el panel «Detección YOLO» |
| `/cuadrirotor/viento` | ROS 2 → Gazebo | La fuerza del viento, si se activa |

Los nodos que arranca la misión de búsqueda:

| Nodo | Recibe | Publica | Para qué sirve |
| --- | --- | --- | --- |
| `detector_yolo` | `/cuadrirotor/camara` | `/cuadrirotor/detecciones`, `/cuadrirotor/camara_yolo` | **Aquí va tu `best.pt`.** Pasa cada imagen por la red y publica las cajas |
| `busqueda_incendio` | `/cuadrirotor/detecciones`, `/cuadrirotor/odometria` | `/cuadrirotor/consigna`, `/cuadrirotor/foco_estimado` | Decide a dónde volar: patrulla, sigue el humo, calcula dónde está el fuego, baja y lo orbita |
| `controlador_sta` | `/cuadrirotor/consigna`, `/cuadrirotor/odometria` | `/cuadrirotor/motores` | Calcula la velocidad de cada rotor para llevar el dron a la consigna |
| `ros_gz_bridge` | — | — | El puente de la tabla anterior |

Tres reglas que se usan en todo el manual:

- `colcon build` compila los paquetes de `src/` y deja el resultado en `install/`; ROS 2 usa lo de `install/`.
- `source install/setup.bash` le dice a la terminal dónde está lo compilado. Va **en cada terminal nueva**.
- Los nodos usan el reloj de Gazebo (`/clock`). Si tu computadora es lenta, la simulación va más despacio, pero los cálculos no cambian.

![recorrido de una imagen · de la cámara a los motores](img/diagrama_recorrido_imagen.png)

Todas las flechas que salen de Gazebo o llegan a él pasan por el puente `ros_gz_bridge`. Si tu red no publica `fuego` o `humo` en `/cuadrirotor/detecciones`, la búsqueda no tiene a dónde llevar al dron.

## Cómo aprender ROS 2 con este manual

Mientras usas tu red en la simulación, seis prácticas te enseñan a manejar ROS 2 con lo que está corriendo: cada una va en el paso donde ya tienes lo que necesita. Se hacen en una **segunda terminal**, con la simulación del paso 9 abierta, y no cambian nada del repositorio.

| Práctica | Dónde | Qué aprendes | Comandos |
| --- | --- | --- | --- |
| 1 | Paso 9 | Qué arranca un launch y qué argumentos acepta | `ros2 launch --show-args` |
| 2 | Paso 10 | Quién publica y quién escucha cada tópico, cómo es cada mensaje, el mapa de nodos | `ros2 node info`, `ros2 interface show`, `ros2 topic echo --field`, `rqt_graph` |
| 3 | Paso 11 | Seguir la misión, grabarla, graficarla y reproducirla | `ros2 topic echo`, `ros2 bag record`, `ros2 bag info`, `ros2 bag play` |
| 4 | Paso 12 | Cambiar parámetros sin detener la simulación | `ros2 param list`, `ros2 param set`, `ros2 param dump` |
| 5 | Paso 13 | Publicar mensajes tú mismo y ver cómo reacciona el dron | `ros2 topic pub` |
| 6 | Paso 14 | Escribir tu propio nodo en Python | `rclpy`, `ros2 node info`, `ros2 topic echo` |

Las figuras de las prácticas se numeran P1, P2, … y también son capturas de una prueba real. Necesitas el repositorio actualizado (paso 7.3): los programas de las prácticas se agregaron en diciembre de 2026.

## Paso 7. Preparar la computadora

Se hace una sola vez: instalar ROS 2 y Gazebo, clonar y compilar el repositorio, y crear el entorno de Python para tu red. Si ya usas el repositorio, ve directo a 7.3.

### 7.1 Instalar ROS 2 Jazzy y Gazebo Harmonic

En Ubuntu 24.04 (comandos de la [guía oficial de ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)):

1. Activa el repositorio Universe:

   ```bash
   sudo apt install software-properties-common && sudo add-apt-repository universe
   ```
2. Agrega el repositorio de ROS 2:

   ```bash
   sudo apt update && sudo apt install curl -y
   export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
   curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
   sudo dpkg -i /tmp/ros2-apt-source.deb
   ```
3. Instala ROS 2, Gazebo y lo que usa el proyecto (`ros-jazzy-ros-gz` trae Gazebo Harmonic y el puente; `ros-dev-tools` trae `colcon`):

   ```bash
   sudo apt update && sudo apt upgrade -y
   sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-actuator-msgs ros-jazzy-vision-msgs ros-dev-tools git python3-venv
   ```
4. Haz que cada terminal nueva cargue ROS 2:

   ```bash
   echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && source ~/.bashrc
   ```

**Comprueba:** `printenv ROS_DISTRO` debe responder `jazzy`, y `gz sim --version` debe mostrar `Gazebo Sim, version 8` seguido de más números (Harmonic es la versión 8).

![Terminal: printenv ROS_DISTRO responde jazzy y gz sim --version responde Gazebo Sim, version 8.10.0](img/f01_comprobar_ros2_gazebo.png)

*Figura 1. Las dos comprobaciones del paso 7.1.*

### 7.2 Clonar y compilar el repositorio

1. Descarga el repositorio. Se clona directamente como workspace, en `~/ros2_ws`:

   ```bash
   git clone https://github.com/jairoroke/Deteccion-basica-de-Incendio-con-ROS2-Gazebo-Ubuntu.git ~/ros2_ws
   ```
2. Compílalo. Debe terminar con `Summary: 2 packages finished`:

   ```bash
   cd ~/ros2_ws && colcon build --symlink-install
   ```
3. Haz que cada terminal nueva cargue lo que compilaste:

   ```bash
   echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc && source ~/.bashrc
   ```

**Comprueba:** `ros2 pkg list | grep cuadrirotor` debe mostrar `cuadrirotor_gz_plugins` y `cuadrirotor_sim`.

![Terminal: git clone, colcon build con Summary: 2 packages finished, y ros2 pkg list con los dos paquetes](img/f02_clonar_compilar.png)

*Figura 2. Clonar, compilar y comprobar. Lo importante está resaltado: `Summary: 2 packages finished` y los dos paquetes.*

### 7.3 Si ya tenías el repositorio: actualízalo

El revisor de modelos del paso 8, el ajuste de confianza del paso 12 y los programas `seguir_dron.py` y `grabar_camara.py` se agregaron en noviembre de 2026; los de las prácticas de ROS 2 (`alerta_incendio.py`, `graficar_vuelo.py` y los parámetros en vivo), en diciembre. Descárgalos y vuelve a compilar (si lo clonaste en otra carpeta, cámbiala):

```bash
cd ~/ros2_ws && git pull && colcon build --symlink-install
```

Si `git pull` se queja de cambios locales, guárdalos con `git stash`, repite el comando y recupéralos con `git stash pop`.

### 7.4 Crear el entorno de Python de YOLO

Es el equivalente de `pip install ultralytics opencv-python` del manual anterior, pero en un entorno aparte. `--system-site-packages` deja que ese Python vea también las librerías de ROS 2, porque el detector usa las dos; los límites `<` evitan choques con las versiones de Ubuntu 24.04.

```bash
python3 -m venv --system-site-packages ~/.venvs/yolo
~/.venvs/yolo/bin/pip install -U ultralytics "numpy<2" "opencv-python<4.12" "setuptools<80"
```

`-U` instala la versión más reciente de Ultralytics. Importa: tu `best.pt` se entrenó en Colab con la más reciente, y una versión más vieja puede no cargarlo.

**Comprueba:** este comando debe imprimir la versión de Ultralytics (por ejemplo `8.4.203`), sin errores:

```bash
~/.venvs/yolo/bin/python -c "import ultralytics, rclpy; print(ultralytics.__version__)"
```

![Terminal: el Python del entorno de YOLO importa ultralytics y rclpy e imprime 8.4.202](img/f03_entorno_yolo.png)

*Figura 3. El entorno de YOLO ve Ultralytics y ROS 2 a la vez.*

### 7.5 Solo en Windows con WSL2 y GPU NVIDIA

Agrega estas dos líneas al final de `~/.bashrc`; sin ellas Gazebo dibuja con el procesador y va lento:

```bash
export GALLIUM_DRIVER=d3d12
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
```

## Paso 8. Probar el modelo con imágenes del dron simulado

Antes de abrir Gazebo, `scripts/probar_modelo.py` pasa tu red por 4 imágenes de la cámara del dron simulado y te dice si está lista. Es el equivalente de ponerle fotos enfrente a la webcam, y tarda segundos.

### 8.1 Copia tu modelo al paquete

Ponle un nombre que identifique a tu equipo y no reemplaces el modelo del profesor (`incendio_yolo26n.pt`), para poder compararlos:

```bash
cp ~/Descargas/best.pt ~/ros2_ws/src/cuadrirotor_sim/yolo/modelo_equipo1.pt
```

Cambia `~/Descargas/best.pt` por donde quedó tu archivo: en Ubuntu en inglés la carpeta es `~/Downloads`, y en WSL2 las descargas de Windows están en `/mnt/c/Users/<tu usuario>/Downloads/`. Si lo bajaste de Drive, el original está en `MyDrive/yolo_dron/entrenamiento/weights/best.pt`.

### 8.2 Ejecuta el revisor

```bash
cd ~/ros2_ws/src/cuadrirotor_sim && ~/.venvs/yolo/bin/python scripts/probar_modelo.py yolo/modelo_equipo1.pt
```

Revisa tres cosas, en este orden:

1. **Que el modelo cargue y sea de detección** (cajas), con qué tamaño de imagen se entrenó y con qué versión de Ultralytics lo estás abriendo.
2. **Que sus clases se llamen `fuego` y `humo`**, en minúsculas y sin acento. Es lo que busca el nodo de búsqueda.
3. **Cómo detecta en las imágenes de prueba**, con el mismo umbral que el detector (0.35), y cuánto tarda por imagen.

Así se ve un modelo listo (salida real):

![Terminal: el revisor con un modelo listo; las líneas OK y el comando final están resaltados](img/f04_revisor_modelo_listo.png)

*Figura 4. El revisor con un modelo listo: las cuatro imágenes OK y, al final, el comando para el paso 9.*

La última línea es el comando exacto del paso 9: cópialo. Las imágenes de prueba están en `yolo/imagenes_prueba/`:

| Imagen | Qué muestra | Qué debe detectar |
| --- | --- | --- |
| `01_fuego_humo_lejos.jpg` | El incendio a lo lejos, como lo ve el dron al patrullar | fuego y humo |
| `02_fuego_cerca.jpg` | Las llamas de cerca, como en el descenso | fuego |
| `03_fuego_humo_bosque.jpg` | El incendio en el mundo `bosque`, entre pinos y robles | fuego y humo |
| `04_sin_fuego_arboles.jpg` | Solo árboles | nada: si marca fuego, es una falsa alarma |

Abre la carpeta `prueba_modelo/` y mira las imágenes: tienen las cajas dibujadas como en el panel de Gazebo. Una línea que dice `REVISAR` te dice qué esperaba ver; por ejemplo, `04_sin_fuego_arboles.jpg -> fuego 0.78 REVISAR` significa que tu red confunde los árboles con fuego. Para probar con tus propias fotos agrega `--imagenes ~/fotos/*.jpg`.

![Las cuatro imágenes de prueba marcadas: fuego y humo lejos, fuego cerca, fuego y humo en el bosque, y árboles sin marcas](img/f05_imagenes_prueba_marcadas.jpg)

*Figura 5. La carpeta `prueba_modelo/`: las cajas de tu red sobre las cuatro imágenes. En la última no debe haber ninguna.*

### 8.3 Si tus clases tienen otro nombre

Si en Roboflow las llamaste distinto (por ejemplo `fire` y `smoke`, o `Fuego` con mayúscula), el revisor lo marca y sugiere cómo renombrarlas:

![Terminal: el revisor con un modelo de clases fire y smoke marca FALTA y sugiere --renombrar fire=fuego smoke=humo](img/f06_revisor_faltan_clases.png)

*Figura 6. Un modelo con las clases `fire` y `smoke`: el revisor marca lo que falta y sugiere el renombrado.*

Escribe una copia con los nombres correctos; los pesos no cambian, solo los nombres:

```bash
~/.venvs/yolo/bin/python scripts/probar_modelo.py yolo/modelo_equipo1.pt --renombrar fire=fuego smoke=humo --salida yolo/modelo_equipo1_es.pt
```

![Terminal: el revisor guarda modelo_equipo1_es.pt con las clases fuego y humo y lo da por listo](img/f07_revisor_renombrar.png)

*Figura 7. La copia renombrada ya tiene `fuego` y `humo` y pasa las cuatro pruebas.*

El revisor prueba la copia en seguida. A partir de aquí usa `modelo_equipo1_es.pt`.

### 8.4 Si alguna imagen dice REVISAR

Una red entrenada solo con fotos reales puede no reconocer el fuego y el humo del simulador, que se dibujan distinto. Es el mismo problema del manual anterior, cuando las fotos del teléfono no se parecían a lo que veía la cámara del dron, y se resuelve igual: con imágenes de esa cámara (ver «Si detecta mal»). Puedes seguir al paso 9 para ver cómo se comporta en vuelo.

## Paso 9. Conectar tu modelo a la cámara del dron en Gazebo

En el manual anterior cambiabas `CAMARA = 0` por `1` para leer el receptor FPV. Aquí la cámara ya está conectada: Gazebo la publica y el puente la lleva al detector. Lo único que indicas es qué red usar, con el argumento `modelo_yolo:=`.

### 9.1 Primero, con el modelo del profesor

Así sabes que la simulación funciona antes de cambiar nada. El detector usa `yolo/incendio_yolo26n.pt` cuando no indicas otro:

```bash
ros2 launch cuadrirotor_sim simulacion.launch.py mundo:=incendio controlador:=sta mision:=busqueda
```

Se abre Gazebo, aparece el dron en un claro y despega. Ciérralo con **Ctrl+C** en la terminal (el equivalente de la tecla q del manual anterior).

### 9.2 Ahora con tu modelo

El mismo comando, más `modelo_yolo:=` con la ruta completa de tu archivo:

```bash
ros2 launch cuadrirotor_sim simulacion.launch.py mundo:=incendio controlador:=sta mision:=busqueda modelo_yolo:=~/ros2_ws/src/cuadrirotor_sim/yolo/modelo_equipo1.pt
```

Qué significa cada argumento:

| Argumento | Valor | Qué elige | Otros valores |
| --- | --- | --- | --- |
| `mundo` | `incendio` | El escenario: terreno, árboles y el foco de incendio en (8, 5) m | `bosque`: 85 pinos y robles, más difícil |
| `controlador` | `sta` | Quién mueve los motores: control super-twisting adaptativo | `pd`; `ardupilot` (piloto automático ArduPilot) |
| `mision` | `busqueda` | Qué hace el dron: buscar el incendio con tu red | `hover` (quieto a 3 m), `orbita` (sin buscar) |
| `modelo_yolo` | tu `.pt` | La red que usa el detector | vacío: el modelo del profesor |
| `confianza_yolo` | 0.35 si no lo escribes | Desde qué confianza se marca una caja (paso 12) | de 0 a 1 |
| `viento` | `false` si no lo escribes | Una fuerza de viento sobre el dron | `true` |

### 9.3 Qué debes ver

**En la terminal**, a los pocos segundos, esta línea con el nombre de **tu** archivo y tus clases:

![Terminal del launch: arrancan gazebo, el puente, controlador_sta, detector_yolo y busqueda_incendio; resaltada la línea YOLO listo con modelo_equipo1.pt](img/f08_terminal_launch.png)

*Figura 8. La terminal del launch. La línea resaltada confirma que el detector cargó tu archivo con tus clases.*

`dispositivo cpu` significa que corre en el procesador; `dispositivo 0`, que usa la GPU.

**En Gazebo** se abre esta ventana:

![Ventana de Gazebo al arrancar, con cinco partes numeradas: panel Detección YOLO, vista 3D, árbol de entidades, botones de pausa y factor de tiempo real](img/f09_gazebo_partes.jpg)

*Figura 9. Gazebo al arrancar, con sus partes numeradas.*

1. **Panel «Detección YOLO»:** la cámara del dron con las cajas de tu red, igual que la ventana «Deteccion» del manual anterior. Al principio solo ve pasto: el dron está en el suelo, en un claro en (-40, -35) m.
2. **Vista 3D del mundo.** Arranca mirando al incendio, en (8, 5) m, así que el dron queda fuera de cuadro.
3. **Árbol de entidades** (*Entity Tree*): los modelos del mundo, entre ellos `cuadrirotor`.
4. **Pausa, avance y reinicio** de la simulación. En pausa, el dron también se detiene.
5. **Factor de tiempo real:** 59 % significa que la simulación va a poco más de la mitad de la velocidad real. Es normal sin GPU, y los resultados no cambian.

Para que la vista 3D siga al dron, en otra terminal:

```bash
cd ~/ros2_ws/src/cuadrirotor_sim && ~/.venvs/yolo/bin/python scripts/seguir_dron.py
```

![Gazebo con la vista detrás del dron durante la patrulla; al fondo, el incendio](img/f10_seguir_dron.jpg)

*Figura 10. Con `seguir_dron.py`, la vista va detrás del dron. Aquí patrulla a 15 m y el incendio aparece al fondo. Ctrl+C deja de seguirlo.*

En el panel:

- Cada objeto lleva su caja y una etiqueta con la clase y la confianza: `fuego` en naranja, `humo` en celeste. Otra clase se dibuja en blanco.
- El objetivo (el fuego más confiable o, si no hay fuego, el humo) lleva esquinas gruesas y una línea desde el centro de la imagen.
- La barra de arriba muestra cuánto tardó la red en esa imagen y el conteo por clase, por ejemplo `YOLO26  42 ms  |  fuego: 1  humo: 1`. Dice YOLO26 aunque tu red sea YOLO11: es solo el título.

![Panel Detección YOLO durante la aproximación: humo 0.92 y fuego 0.96 encuadrados, el fuego con esquinas gruesas](img/f11_panel_deteccion.jpg)

*Figura 11. El panel durante la aproximación: humo 0.92 y fuego 0.96. El fuego es el objetivo: esquinas gruesas y una línea desde el centro de la imagen. La barra marca 525 ms por imagen porque esta computadora no tiene GPU.*

### Práctica de ROS 2 · 1. El launch y sus argumentos

`ros2 launch` arranca de una vez todo lo que describe un archivo de launch: aquí, Gazebo, el dron, el puente y los nodos. Para ver qué argumentos acepta, sin abrir el archivo:

```bash
ros2 launch cuadrirotor_sim simulacion.launch.py --show-args
```

![Terminal: ros2 launch --show-args lista los argumentos mundo, vehiculo, gui, controlador, mision, modelo_yolo, confianza_yolo y su valor por omisión](img/p01_launch_show_args.png)

*Figura P1. Los argumentos del launch con su valor por omisión (default). Resaltados, los que usas en este manual.*

- Un argumento se escribe `nombre:=valor`. El que no escribes toma su valor por omisión: por eso no hace falta `vehiculo:=tarot650pro`.
- `ros2 run` arranca **un** nodo; `ros2 launch`, **varios** a la vez y con sus parámetros. Por ejemplo, el launch arranca `detector_yolo` con el parámetro `modelo` igual a lo que pusiste en `modelo_yolo:=`; en la práctica 2 lo verás.
- **Pruébalo:** abre `launch/simulacion.launch.py` y busca `DeclareLaunchArgument('confianza_yolo'`: así se declara un argumento y su texto de ayuda.

## Paso 10. Comprobar con las herramientas de ROS 2

Con la simulación corriendo, abre **otra terminal** (Ctrl+Alt+T): desde ahí puedes ver qué nodos están vivos, qué viaja por cada tópico y con qué parámetros arrancó tu detector, sin detener nada. Si no agregaste las líneas `source` a `~/.bashrc` (paso 7), escríbelas antes en esta terminal.

1. **Los nodos y los tópicos.** Deben estar los cuatro nodos y, entre los tópicos, la cámara, la imagen marcada y las detecciones (resaltados en la figura 12):

   ```bash
   ros2 node list
   ```

   ```bash
   ros2 topic list -t
   ```

   ![Terminal: ros2 node list con los cuatro nodos y ros2 topic list -t con todos los tópicos y sus tipos](img/f12_nodos_topicos.png)

   *Figura 12. Los nodos y los tópicos de la simulación, con el tipo de mensaje de cada tópico entre corchetes.*
2. **Quién escribe y quién lee las detecciones, y cuántas imágenes por segundo procesa tu red.** Debe haber 1 publicador (tu detector) y 1 suscriptor (la búsqueda). El detector toma una imagen cada 0.1 s, así que el máximo es 10 por segundo. Detén la medición con Ctrl+C:

   ```bash
   ros2 topic info /cuadrirotor/detecciones
   ```

   ```bash
   ros2 topic hz /cuadrirotor/camara_yolo
   ```

   ![Terminal: ros2 topic info con 1 publicador y 1 suscriptor, y ros2 topic hz con un promedio cercano a 1 por segundo](img/f13_topic_info_hz.png)

   *Figura 13. En esta computadora sin GPU y con la ventana de Gazebo abierta, el detector procesó cerca de 1 imagen por segundo, y aun así el dron encontró el fuego. El primer aviso solo dice que la medición empezó antes de que llegara la primera imagen.*
3. **Lo que tu red le entrega a la búsqueda.** Muestra un solo mensaje:

   ```bash
   ros2 topic echo --once /cuadrirotor/detecciones
   ```

   ![Terminal: un mensaje de detecciones con class_id fuego, score 0.96 y la caja en píxeles](img/f14_topic_echo_detecciones.png)

   *Figura 14. Una detección de fuego, recortada: se quitó la lista larga de ceros de `covariance`, que este proyecto no usa.*

   Hay un elemento en `detections` por cada caja. Los campos que importan están resaltados: `class_id` (la clase, tal como se llama en tu red), `score` (la confianza), `x` y `y` del centro de la caja, y `size_x` y `size_y` (ancho y alto), todo en píxeles. Si sale `detections: []`, tu red no ve nada en ese momento: repítelo cuando el panel muestre cajas.
4. **Con qué parámetros arrancó cada nodo.** El modelo debe ser tu archivo; las confianzas, 0.35 y 0.45 si no las cambiaste:

   ```bash
   ros2 param get /detector_yolo modelo
   ```

   ```bash
   ros2 param get /detector_yolo confianza
   ```

   ```bash
   ros2 param get /busqueda_incendio confianza
   ```

   ![Terminal: los tres parámetros, con la ruta de modelo_equipo1.pt, 0.35 y 0.45](img/f15_param_get.png)

   *Figura 15. Los parámetros con que arrancaron el detector y la búsqueda.*
5. **El mapa de nodos y tópicos** (opcional). `rqt_graph` dibuja el diagrama de la sección «Cómo funcionan ROS 2 y Gazebo» con lo que está corriendo de verdad:

   ```bash
   rqt_graph
   ```
6. **La imagen marcada en una ventana aparte** (opcional), más grande que el panel de Gazebo:

   ```bash
   ros2 run rqt_image_view rqt_image_view /cuadrirotor/camara_yolo
   ```

### Práctica de ROS 2 · 2. Explorar el grafo

El grafo de ROS 2 es quién habla con quién: los nodos y los tópicos que los unen. Estos cuatro comandos lo muestran mientras el dron vuela.

1. **Qué escucha y qué publica un nodo:**

   ```bash
   ros2 node info /detector_yolo
   ```

   ![Terminal: ros2 node info /detector_yolo con sus suscripciones /clock y /cuadrirotor/camara y sus publicadores /cuadrirotor/camara_yolo y /cuadrirotor/detecciones](img/p02_node_info_detector.png)

   *Figura P2. El detector escucha la cámara (Subscribers) y publica la imagen marcada y las detecciones (Publishers), cada una con su tipo de mensaje. `/clock`, `/rosout` y `/parameter_events` los usan todos los nodos: el reloj, los avisos y los cambios de parámetros.*
2. **Cómo es un mensaje por dentro:**

   ```bash
   ros2 interface show --no-comments vision_msgs/msg/Detection2DArray
   ```

   ![Terminal: la definición de Detection2DArray con sus campos anidados; resaltados class_id, score, size_x y size_y](img/p03_interface_detecciones.png)

   *Figura P3. La forma de un mensaje de detecciones: la sangría dice qué va dentro de qué, y `[]` marca una lista (una detección por caja). Resaltados, los campos que usa la búsqueda.*
3. **Solo una parte de un mensaje**, con `--field`. Aquí, la posición del dron:

   ```bash
   ros2 topic echo --once --field pose.pose.position /cuadrirotor/odometria
   ```

   ![Terminal: la posición del dron x -39.98, y -34.99, z 7.6](img/p04_echo_posicion.png)

   *Figura P4. El dron en el claro de salida, subiendo: va en 7.6 m de altura. Antes pueden salir avisos `A message was lost!!!`: la odometría llega cientos de veces por segundo y la terminal no alcanza a mostrarlas todas; no es un error.*
4. **El mapa completo**, en una ventana:

   ```bash
   rqt_graph
   ```

   ![rqt_graph en modo Nodes only: ros_gz_bridge, detector_yolo, busqueda_incendio, controlador_sta y alerta_incendio unidos por flechas con el nombre de cada tópico](img/p05_rqt_graph_nodos.jpg)

   *Figura P5. `rqt_graph` en modo «Nodes only»: cada óvalo es un nodo y cada flecha, un tópico. Es el diagrama de la sección «Cómo funcionan ROS 2 y Gazebo», dibujado por ROS 2 con lo que corre de verdad. Aparece también `/alerta_incendio`, el nodo que escribirás en la práctica 6.*

   ![rqt_graph en modo Nodes/Topics: los tópicos de /cuadrirotor como rectángulos entre los nodos](img/p06_rqt_graph_topicos.jpg)

   *Figura P6. En modo «Nodes/Topics (active)» los tópicos son rectángulos. El modo se elige en la lista de arriba a la izquierda; el botón a su izquierda vuelve a dibujar el grafo, por ejemplo después de arrancar un nodo nuevo.*

**Pruébalo:** corre `ros2 node info /busqueda_incendio` y compáralo con la tabla de nodos del principio: ¿qué tópicos escucha y cuáles publica?

## Paso 11. La misión de búsqueda: tu red en vuelo

En la búsqueda, el nodo `busqueda_incendio` decide a dónde volar solo con lo que reporta tu red; nunca usa la posición real del fuego. Por eso aquí se ve qué tan buena es: si el dron encuentra el incendio, qué tan cerca del foco real, en (8, 5) m, lo ubica, y cuánto tarda.

![estados de la búsqueda · 6 estados, 2 desvíos](img/diagrama_estados_busqueda.png)

En azul, los estados en los que tu red manda: si no ve humo, el dron se queda patrullando; si no ubica el foco, nunca baja.

![Cuatro capturas de Gazebo con la vista detrás del dron: patrulla con el humo a lo lejos, aproximación, descenso entre el humo y órbita sobre el fuego](img/f16_mision_gazebo.jpg)

*Figura 16. La misión con un modelo de alumno, vista con `seguir_dron.py`. En cada captura, el panel de la derecha muestra lo que ve la red: el humo y el fuego pequeños a lo lejos, los dos encuadrados en la aproximación, solo humo en el descenso y el fuego de cerca en la órbita.*

### 11.1 Los avisos en la terminal

Cada cambio de estado deja un aviso en la terminal del launch. Estos son los de la prueba de la figura 16:

![Terminal: los avisos de busqueda_incendio, de despegue a orbita, con el foco estimado en (7.8, 4.9) y luego (7.9, 4.9)](img/f17_avisos_busqueda.png)

*Figura 17. Los avisos de la búsqueda, del despegue a la órbita. El foco estimado termina en (7.9, 4.9); el real está en (8, 5).*

| Estado | Qué hace el dron | Pasa al siguiente cuando |
| --- | --- | --- |
| `despegue` | Sube en vertical a 15 m, sobre las copas | Llega a 15 m |
| `patrulla` | Recorre el bosque en zigzag con la cámara hacia adelante | Tu red ve humo en 3 imágenes seguidas, o ya hay un foco estimado |
| `hacia_humo` | Vuela hacia donde vio el humo | Hay foco estimado; si pierde el humo 6 s, vuelve a patrullar («Se perdió el humo») |
| `aproximacion` | Va al punto más cercano de un anillo de 4 m alrededor del foco estimado, a 15 m, mirando al foco | Llega a ese punto |
| `descenso` | Baja a 3 m dentro del claro | Llega a 3 m mirando al foco |
| `orbita` | Da vueltas al foco estimado con la cámara apuntándole | Sigue hasta que cierras con Ctrl+C |

### 11.2 Cómo usa la búsqueda tus detecciones

- **Solo `fuego` y `humo`**, con confianza de al menos **0.45**. Las detecciones entre 0.35 y 0.45 se ven en el panel, pero no guían al dron (paso 12).
- **Solo mientras busca:** en la patrulla, el vuelo hacia el humo y la aproximación. En el despegue, el descenso y la órbita las ignora.
- **El humo da la dirección.** La columna sale del foco, así que el dron vuela hacia ella. Si ve humo desde varios lugares sin ver llamas, también puede ubicar el foco cruzando esas direcciones (aviso «Foco estimado con humo (triangulación)»).
- **El fuego da la posición.** Por el centro de cada caja de fuego traza el rayo de la cámara hasta 1.1 m sobre el suelo, la mitad de la altura de las llamas. Con 5 de esos puntos toma la mediana: ese es el foco estimado. Por eso importa que tus cajas estén bien centradas en las llamas.
- **Las cajas que tocan el borde de la imagen no ubican el foco**, porque su centro no es el del fuego; sí cuentan como vistas.
- **Falsas alarmas lejanas:** con un foco ya estimado, una caja de fuego que cae a más de 4 m de él se descarta, por ejemplo un árbol que tu red tomó por fuego.

### 11.3 Cómo evaluar tu red en vuelo

- **¿Llega a `[orbita]`?** Si se queda en `patrulla` o repite «Se perdió el humo», tu red casi no ve el humo o lo ve con poca confianza.
- **El error del foco.** Compara el último foco (el del aviso de `descenso`) con el real, (8, 5): en la prueba de arriba, (7.9, 4.9) queda a unos 0.14 m. Para seguirlo en vivo: `ros2 topic echo /cuadrirotor/foco_estimado`.
- **El tiempo** entre `patrulla` y `orbita`, en la hora de los avisos.
- **Un escenario más difícil:** repite con `mundo:=bosque`, donde las copas tapan parte del fuego, y con `viento:=true`.

Anota los resultados de cada versión de tu red, como el mAP50 en el manual anterior, para compararlas.

### Práctica de ROS 2 · 3. Seguir, grabar y reproducir la misión

Los avisos de la terminal del launch son para personas; los tópicos son para otros programas. Aquí sigues la misión por sus tópicos, la grabas y la vuelves a ver sin simulación.

1. **Los estados, como los publica la búsqueda.** El tópico solo recibe un mensaje cuando el estado cambia, así que el comando se queda esperando entre uno y otro:

   ```bash
   ros2 topic echo /cuadrirotor/busqueda/estado
   ```

   ![Terminal: ros2 topic echo /cuadrirotor/busqueda/estado muestra patrulla, hacia_humo, aproximacion, descenso y orbita](img/p07_echo_estado.png)

   *Figura P7. Los cinco cambios de estado de la misión, uno por mensaje `std_msgs/String`.*
2. **Grabar el vuelo con `ros2 bag`.** Arráncalo antes del despegue, o cuando quieras, y detenlo con Ctrl+C. Graba solo los tópicos que nombras:

   ```bash
   cd ~ && ros2 bag record -o vuelo1 --topics /cuadrirotor/detecciones /cuadrirotor/odometria /cuadrirotor/foco_estimado /alerta_incendio
   ```

   ```bash
   ros2 bag info vuelo1
   ```

   ![Terminal: ros2 bag record graba en vuelo1 y ros2 bag info muestra 195 s, 61192 mensajes y cuántos hay de cada tópico](img/p08_bag_record_info.png)

   *Figura P8. Una grabación de 195 s: 60 784 mensajes de odometría (unos 300 por segundo, por eso el bag pesa 44.9 MiB), 213 de detecciones, 66 focos estimados y 129 alertas.*
3. **Graficar el vuelo grabado**, sin simulación:

   ```bash
   cd ~/ros2_ws/src/cuadrirotor_sim && ~/.venvs/yolo/bin/python scripts/graficar_vuelo.py ~/vuelo1
   ```

   ![Terminal: graficar_vuelo.py lee 6079 posiciones y 66 focos y guarda vuelo1.png](img/p09_graficar_vuelo_terminal.png)

   ![Gráfica del vuelo: la altura sube a 15 m, se mantiene en la aproximación, baja a 3 m y queda en la órbita; a la derecha, la ruta desde (-40, -35) hasta el foco, con el foco real en (8, 5) y el estimado en (7.9, 4.9)](img/p09_grafica_vuelo.png)

   *Figura P9. `~/vuelo1.png`: a la izquierda, la altura (sube a 15 m, baja a 3 m para orbitar); a la derecha, la ruta vista desde arriba, del claro de salida al foco. El foco estimado, (7.9, 4.9), cae sobre el real, (8, 5).*

   `graficar_vuelo.py` es un ejemplo de cómo leer un bag desde Python con `rosbag2_py`: su función leer tiene unas 15 líneas.
4. **Reproducir lo grabado.** `ros2 bag play` vuelve a publicar los mensajes con su ritmo original, como si la misión estuviera ocurriendo. En una terminal reproduce las alertas desde el segundo 32 y en otra escúchalas:

   ```bash
   ros2 bag play vuelo1 --topics /alerta_incendio --start-offset 32
   ```

   ```bash
   ros2 topic echo /alerta_incendio std_msgs/msg/String
   ```

   ![Dos terminales: ros2 bag play reproduce /alerta_incendio y ros2 topic echo recibe los avisos de fuego](img/p10_bag_play.png)

   *Figura P10. Las alertas grabadas vuelven a llegar sin Gazebo. Al escuchar un tópico que todavía no existe hay que darle el tipo de mensaje (`std_msgs/msg/String`).*

**Pruébalo:** graba un vuelo con tu modelo y otro con el del profesor, y compara sus gráficas: ¿cuál llega antes a la órbita?

## Paso 12. Ajustar los umbrales de confianza

Hay dos umbrales en lugar del `CONFIANZA = 0.4` del manual anterior: el del detector decide qué cajas se dibujan y publican, y el de la búsqueda, cuáles guían al dron.

| Umbral | Valor | Qué controla | Dónde se cambia |
| --- | --- | --- | --- |
| Del detector | 0.35 | Desde qué confianza una caja se **dibuja y publica** | Argumento del launch `confianza_yolo:=` |
| De la búsqueda | 0.45 | Desde qué confianza una caja **guía al dron** | `config/parametros.yaml`, sección `busqueda_incendio`, `confianza` |
| Confirmación del humo | 3 imágenes | Cuántas imágenes seguidas con humo hacen que el dron vaya hacia él | `config/parametros.yaml`, `confirmar` |

La regla es la del manual anterior: súbelos si hay falsas alarmas y bájalos si se le escapan objetos. El de la búsqueda debe ser igual o mayor que el del detector, porque la búsqueda nunca recibe las cajas que el detector descarta.

### 12.1 El umbral del detector

Se cambia al lanzar, sin editar nada. Por ejemplo, 0.5:

```bash
ros2 launch cuadrirotor_sim simulacion.launch.py mundo:=incendio controlador:=sta mision:=busqueda confianza_yolo:=0.5 modelo_yolo:=~/ros2_ws/src/cuadrirotor_sim/yolo/modelo_equipo1.pt
```

La línea `YOLO listo` debe mostrar `umbrales {'fuego': 0.5, 'humo': 0.5}`.

![Terminal: el launch con confianza_yolo:=0.5 y la línea YOLO listo con umbrales 0.5 resaltada](img/f18_umbral_launch.png)

*Figura 18. Con `confianza_yolo:=0.5`, el detector arranca con umbral 0.5 para las dos clases.*

### 12.2 El umbral de la búsqueda

1. Abre el archivo de parámetros:

   ```bash
   nano ~/ros2_ws/src/cuadrirotor_sim/config/parametros.yaml
   ```
2. Cambia los valores de esta sección:

   ```yaml
   busqueda_incendio:
     ros__parameters:
       confianza: 0.45
       confirmar: 3
   ```
3. Guarda con Ctrl+O y Enter, y sal con Ctrl+X.
4. Vuelve a lanzar la simulación. Con `--symlink-install` no hace falta compilar otra vez: el paquete instalado apunta a este mismo archivo.

![nano con parametros.yaml abierto y el cursor en la línea confianza: 0.45 de busqueda_incendio](img/f19_nano_parametros.png)

*Figura 19. `parametros.yaml` en nano, con el cursor en `confianza` de `busqueda_incendio`. Abajo están los atajos: `^O` (*Write Out*) guarda y `^X` (*Exit*) sale; `^` es la tecla Ctrl.*

**Comprueba** con la simulación corriendo: `ros2 param get /busqueda_incendio confianza` debe responder `Double value is:` y tu nuevo valor.

### 12.3 Cómo elegir

Prueba dos o tres valores, por ejemplo 0.35, 0.5 y 0.6, y compáralos con lo que mide el paso 11.3: si llega a la órbita, el error del foco y el tiempo. Quédate con el que encuentra el fuego sin falsas alarmas. Si ningún valor funciona, el problema es la red, no el umbral: sigue con «Si detecta mal».

### Práctica de ROS 2 · 4. Parámetros en vivo

En el paso 12 cambiaste los umbrales al lanzar o en el archivo. Con `ros2 param` los cambias mientras el dron vuela y ves el efecto al momento en el panel.

1. **Lista los parámetros del detector y sube su umbral a 0.99:**

   ```bash
   ros2 param list /detector_yolo
   ```

   ```bash
   ros2 param set /detector_yolo confianza 0.99
   ```

   ![Terminal: ros2 param list del detector, ros2 param set confianza 0.99 con Set parameter successful y el aviso Umbrales cambiados en la terminal del launch](img/p11_param_set.png)

   *Figura P11. El cambio se acepta y el detector lo confirma en la terminal del launch.*
2. **Mira el panel de Gazebo.** Ninguna detección llega a 0.99, así que las cajas desaparecen:

   ![Panel Detección YOLO en la órbita: a la izquierda, con umbral 0.35, el fuego encuadrado; a la derecha, con 0.99, sin cajas y fuego: 0](img/p12_panel_antes_despues.jpg)

   *Figura P12. El mismo fuego en la órbita, antes (0.35, `fuego: 1`) y después (0.99, `fuego: 0`) del cambio. Como en la órbita la búsqueda ya no usa detecciones, el dron sigue orbitando.*
3. **Regresa el umbral, prueba un cambio que no se permite y guarda la configuración:**

   ```bash
   ros2 param set /detector_yolo modelo otro.pt
   ```

   ```bash
   ros2 param set /detector_yolo confianza 0.35
   ```

   ```bash
   ros2 param set /busqueda_incendio confianza 0.6
   ```

   ```bash
   ros2 param dump /detector_yolo
   ```

   ![Terminal: el cambio de modelo se rechaza con la razón, los umbrales se cambian y ros2 param dump muestra todos los parámetros del detector](img/p13_param_rechazado_dump.png)

   *Figura P13. Solo los umbrales cambian en vivo: el modelo se lee al arrancar y el nodo rechaza el cambio con la razón. `ros2 param dump` imprime todos los parámetros con el formato de `config/parametros.yaml`.*

Dos detalles: escribe los números con punto decimal (`1.0`, no `1`), o ROS 2 responde `Wrong parameter type, expected 'Type.DOUBLE' got 'Type.INTEGER'`; y los cambios en vivo se pierden al cerrar la simulación, así que el valor que te guste ponlo en `config/parametros.yaml` o en `confianza_yolo:=`.

**Pruébalo:** en la patrulla, pon `ros2 param set /busqueda_incendio confianza 0.97`. ¿Qué esperas que haga el dron cuando el panel marque humo con 0.9? Compruébalo y explícalo con el diagrama de estados del paso 11.

## Paso 13. Práctica de ROS 2 · 5. Publicar en un tópico: un empujón de viento

Hasta aquí solo escuchaste tópicos. Con `ros2 topic pub` publicas tú: mandas una fuerza de viento por `/cuadrirotor/viento`, el puente la lleva al plugin `FuerzaViento` de Gazebo, y ves cómo el controlador regresa al dron a su lugar.

Para esta práctica lanza el dron quieto (hover) a 3 m, con el controlador PD y sin detector:

```bash
ros2 launch cuadrirotor_sim simulacion.launch.py mundo:=incendio controlador:=pd mision:=hover yolo:=false
```

Se usa el PD porque cede un poco ante el empujón y se nota; el super-twisting (`sta`) lo rechaza casi por completo (el reto del final).

1. **Qué mensaje espera el tópico:**

   ```bash
   ros2 interface show geometry_msgs/msg/Vector3
   ```

   ![Terminal: la definición de geometry_msgs/msg/Vector3 con float64 x, y, z](img/p14_interface_vector3.png)

   *Figura P14. Un `Vector3` son tres números. Aquí son la fuerza en x, y, z, en newtons, en el marco del mundo.*
2. **Si quieres graficarlo después, grábalo** en otra terminal (Ctrl+C al terminar):

   ```bash
   cd ~ && ros2 bag record -o viento1 --topics /cuadrirotor/odometria /cuadrirotor/viento
   ```
3. **Empuja al dron con 8 N en y, espera unos 15 s y suéltalo con 0 N**, mirando su posición antes, durante y después:

   ```bash
   ros2 topic echo --once --field pose.pose.position /cuadrirotor/odometria
   ```

   ```bash
   ros2 topic pub --times 3 /cuadrirotor/viento geometry_msgs/msg/Vector3 "{x: 0.0, y: 8.0, z: 0.0}"
   ```

   ```bash
   ros2 topic pub --times 3 /cuadrirotor/viento geometry_msgs/msg/Vector3 "{x: 0.0, y: 0.0, z: 0.0}"
   ```

   ![Terminal: la posición y pasa de 0 a 0.72 m con la fuerza de 8 N y regresa a 0 al publicar 0](img/p15_topic_pub_viento.png)

   *Figura P15. Con 8 N en y, el dron se corre 0.72 m y se queda ahí mientras dura la fuerza; al publicar 0, regresa a (0, 0). La fuerza se mantiene hasta que llega otro mensaje, por eso hay que publicar el 0.*
4. **Grafica el empujón** desde el bag:

   ```bash
   cd ~/ros2_ws/src/cuadrirotor_sim && ~/.venvs/yolo/bin/python scripts/graficar_vuelo.py ~/viento1 --eje y
   ```

   ![Terminal: graficar_vuelo.py con --eje y guarda viento1.png](img/p16_graficar_viento_terminal.png)

   ![Gráfica: la posición y sube de 0 a 0.72 m con un pequeño sobrepaso, se mantiene 17 s y regresa a 0](img/p16_grafica_viento.png)

   *Figura P16. El empujón en el tiempo: la posición y sube a 0.72 m con un pequeño sobrepaso, se queda mientras dura el viento y vuelve a 0 cuando la fuerza es 0.*

Por qué 0.72 m: el PD pide una fuerza m · Kp · e para corregir un error e de posición. Quieto, esa fuerza iguala al viento: e = 8 / (2.742 kg × 4) ≈ 0.73 m, casi lo que midió la simulación. Usa `--times 3` y no `--once`: con `--once`, a veces el mensaje sale antes de que el puente se conecte y se pierde.

**Pruébalo:** repite con `controlador:=sta`. Con los mismos 8 N, en nuestra prueba el dron se movió unos 2 cm: el super-twisting adaptativo compensa la fuerza en lugar de cederle un error.

## Paso 14. Práctica de ROS 2 · 6. Escribe tu propio nodo

Un nodo es un programa de Python que usa la librería `rclpy`. Este avisa cuando tu red ve fuego y dice dónde estaba el dron: escucha dos tópicos y publica en uno nuevo. Está en el repositorio como `scripts/alerta_incendio.py`, pero puedes escribirlo tú en un archivo nuevo con este código:

```python
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray


class AlertaIncendio(Node):

    def __init__(self):
        super().__init__('alerta_incendio')                                  # 1. nombre
        self.confianza = self.declare_parameter('confianza', 0.5).value      # 2. parámetro
        self.posicion = None
        self.avisos = 0
        self.create_subscription(Odometry, '/cuadrirotor/odometria',         # 3. suscripciones
                                 self.al_recibir_odometria, 10)
        self.create_subscription(Detection2DArray, '/cuadrirotor/detecciones',
                                 self.al_recibir_detecciones, 10)
        self.pub = self.create_publisher(String, '/alerta_incendio', 10)     # 4. publicador
        self.get_logger().info(f'Esperando fuego con confianza de {self.confianza} o más')

    # 5. Estas funciones las llama ROS 2 cada vez que llega un mensaje.
    def al_recibir_odometria(self, msg):
        p = msg.pose.pose.position
        self.posicion = (p.x, p.y, p.z)

    def al_recibir_detecciones(self, msg):
        if self.posicion is None:
            return
        for d in msg.detections:
            h = d.results[0].hypothesis
            if h.class_id == 'fuego' and h.score >= self.confianza:
                x, y, z = self.posicion
                aviso = String()
                aviso.data = f'Fuego ({h.score:.2f}) con el dron en x={x:.1f} y={y:.1f} z={z:.1f} m'
                self.pub.publish(aviso)
                self.avisos += 1
                # Un aviso en pantalla cada 2 s como máximo; en el tópico van todos.
                self.get_logger().info(f'{aviso.data} (aviso {self.avisos})', throttle_duration_sec=2.0)


def main():
    rclpy.init()
    nodo = AlertaIncendio()
    try:
        rclpy.spin(nodo)       # atiende los mensajes hasta Ctrl+C
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    nodo.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

Las piezas de cualquier nodo:

| Pieza | En el código | Qué hace |
| --- | --- | --- |
| Nombre | `super().__init__('alerta_incendio')` | Así aparece en `ros2 node list` y en `rqt_graph` |
| Parámetro | `declare_parameter('confianza', 0.5)` | Valor que se elige al arrancar con `--ros-args -p confianza:=0.9` |
| Suscripción | `create_subscription(tipo, tópico, función, 10)` | Cada mensaje que llega llama a la función; 10 es cuántos guarda en fila si llegan más rápido de lo que se atienden |
| Publicador | `create_publisher(String, '/alerta_incendio', 10)` | `self.pub.publish(aviso)` manda el mensaje a quien escuche |
| Spin | `rclpy.spin(nodo)` | Espera mensajes y llama a las funciones, hasta Ctrl+C |

1. **Córrelo** con la búsqueda del paso 9 abierta. Solo usa ROS 2, así que basta `python3`:

   ```bash
   cd ~/ros2_ws/src/cuadrirotor_sim && python3 scripts/alerta_incendio.py
   ```

   ![Terminal: alerta_incendio.py espera y luego avisa Fuego (0.91) con el dron en x=-37.5 y=-32.5 z=15.0 m, y sigue avisando mientras el dron se acerca y baja a 3 m](img/p17_alerta_incendio.png)

   *Figura P17. En la patrulla, a 15 m de altura y a casi 60 m del foco, la red ya ve el fuego con 0.91. Los últimos avisos son de la órbita, a 3 m.*
2. **Míralo como ROS 2 lo ve**, en otra terminal:

   ```bash
   ros2 node info /alerta_incendio
   ```

   ```bash
   ros2 topic echo /alerta_incendio
   ```

   ![Terminal: ros2 node info /alerta_incendio con sus dos suscripciones y su publicador, y ros2 topic echo con los avisos](img/p18_node_info_alerta.png)

   *Figura P18. Tu nodo es uno más: dos suscripciones, un publicador y un tópico nuevo que cualquiera puede escuchar. En `rqt_graph` aparece como en la figura P5.*

Un programa suelto como este se corre con `python3`. Para que forme parte del paquete y se arranque con `ros2 run`, se registra en `entry_points` de `setup.py`, como los nodos de `cuadrirotor_sim`.

**Retos:**

- [ ] Arráncalo con `--ros-args -p confianza:=0.9`. ¿Cuántos avisos menos da?
- [ ] Haz que avise también del humo, con otro texto.
- [ ] Cuenta las detecciones de fuego y publica el total cada 5 s (pista: `self.create_timer(5.0, funcion)`).
- [ ] Haz que `confianza` cambie en vivo con `ros2 param set` (pista: `add_on_set_parameters_callback`, como en `cuadrirotor_sim/detector_yolo.py`).

## Si detecta mal: reentrenar con imágenes del simulador

Si tu red no ve el fuego o el humo de Gazebo, o confunde los árboles con fuego, la salida es la del manual anterior: agregar al dataset imágenes de la cámara que usará en vuelo, que aquí es la cámara simulada. `scripts/grabar_camara.py` cumple la función de `capturar_imagenes.py`: guarda una imagen de esa cámara cada cierto tiempo mientras el dron vuela.

1. **Actualiza el repositorio** para tener `grabar_camara.py` y `seguir_dron.py` (paso 7.3):

   ```bash
   cd ~/ros2_ws && git pull && colcon build --symlink-install
   ```
2. **Lanza la búsqueda con el modelo del profesor**, sin `modelo_yolo:=`. Así el dron sí llega al fuego y la cámara pasa por todas las vistas: lejos, en la aproximación, en el descenso y en la órbita. Con una red que no detecta, el dron solo patrullaría.

   ```bash
   ros2 launch cuadrirotor_sim simulacion.launch.py mundo:=incendio controlador:=sta mision:=busqueda
   ```
3. **Graba en otra terminal**, una imagen cada 2 s de tiempo simulado (el manual anterior pedía al menos 1 s entre cuadros, para no repetir casi la misma imagen):

   ```bash
   cd ~/ros2_ws/src/cuadrirotor_sim && ~/.venvs/yolo/bin/python scripts/grabar_camara.py --salida ~/imagenes_dron --periodo 2
   ```

   ![Terminal: grabar_camara.py guarda una imagen cada 2 s; al detenerlo con Ctrl+C dice Listo: 29 imágenes nuevas](img/f20_grabar_camara.png)

   *Figura 20. Una línea por imagen guardada. Deténlo con Ctrl+C cuando el dron lleve un rato orbitando; con `--max 300` se detiene solo al llegar a 300.*
4. **Revisa lo que grabaste.** Un vuelo completo dio 29 imágenes en la prueba, como estas:

   ![Ocho imágenes grabadas en vuelo: pasto sin fuego en la patrulla, el humo a lo lejos, la aproximación, el descenso entre el humo y las llamas de cerca](img/f21_imagenes_grabadas.jpg)

   *Figura 21. Imágenes de `~/imagenes_dron`: primero la patrulla sin fuego, luego el humo a lo lejos, la aproximación y las llamas de cerca. Todas sirven, también las de solo pasto.*

   Repite los pasos 2 y 3 con `mundo:=bosque` y con `viento:=true`, guardando en la misma carpeta: la numeración continúa. Para acercarte a las 400 a 500 por clase del manual anterior hacen falta varios vuelos.
5. **Sube y etiqueta en Roboflow**, en el mismo proyecto (pasos 3 y 4 del manual anterior):
   1. En *Upload Data* sube la carpeta `~/imagenes_dron`. En WSL2 está en Windows como `\\wsl$\Ubuntu\home\<tu usuario>\imagenes_dron`.
   2. Etiqueta las llamas y la columna de humo con **exactamente los mismos nombres de clase que ya usaste**. Si mezclas `fire` y `fuego`, Roboflow crea cuatro clases.
   3. Las imágenes sin fuego ni humo (la patrulla) déjalas sin etiquetas: le enseñan a la red que el pasto y los árboles son fondo.
   4. Genera una versión nueva en *Versions*.
6. **Reentrena en Colab** con el mismo cuaderno (paso 5 del manual anterior), cambiando `project.version(1)` por `project.version(2)` en la celda 4.
7. **Compara las dos versiones** con el paso 8 (revisor) y el paso 11 (vuelo), y quédate con la mejor. Esta tabla sirve para anotarlo:

| Versión | mAP50 de prueba (Colab) | Imágenes OK en el revisor (de 4) | ¿Llega a la órbita? | Foco estimado | Error del foco (m) |
| --- | --- | --- | --- | --- | --- |
| 1 |  |  |  |  |  |
| 2 |  |  |  |  |  |

Otra vía, más rápida pero más técnica: `scripts/capturar_dataset.py` genera imágenes del simulador **ya etiquetadas** (ver el README del repositorio, sección «Detección con YOLO26»). Así se entrenó el modelo del profesor, con 1200 imágenes del mundo `incendio` y 800 de `bosque`.

## Problemas comunes

La mayoría se resuelve con tres comandos: `source`, `git pull` y actualizar Ultralytics.

| Síntoma | Causa probable | Qué hacer |
| --- | --- | --- |
| `ros2: command not found` o `Package 'cuadrirotor_sim' not found` | La terminal no cargó ROS 2 ni el workspace | `source /opt/ros/jazzy/setup.bash` y `source ~/ros2_ws/install/setup.bash`, o las líneas de `~/.bashrc` del paso 7 |
| `can't open file '.../scripts/probar_modelo.py'` (o `grabar_camara.py`, `seguir_dron.py`) | Tu copia del repositorio es anterior a esos programas | Paso 7.3: `git pull` y `colcon build --symlink-install` |
| El revisor o el detector dicen `No se pudo cargar el modelo` o `Can't get attribute ...` | Tu red se entrenó con una versión de Ultralytics más nueva que la tuya | `~/.venvs/yolo/bin/pip install -U ultralytics "numpy<2" "opencv-python<4.12" "setuptools<80"` |
| El revisor dice `es un modelo de 'segment'` | Se entrenó para segmentación, no para cajas | En Roboflow, proyecto de *Object Detection*; en Colab, `yolo11s.pt` (sin `-seg`) |
| El revisor dice `FALTA: ['fuego', 'humo']` | Tus clases tienen otro nombre | Paso 8.3: `--renombrar` |
| El launch se detiene con `No se encontró el modelo YOLO: ...` | La ruta de `modelo_yolo:=` está mal escrita; el aviso muestra la que buscó | Compárala con `ls ~/ros2_ws/src/cuadrirotor_sim/yolo/` |
| El launch se detiene con `No se encontró el entorno de Python de YOLO` | No existe `~/.venvs/yolo` | Paso 7.4 |
| `[ERROR] [detector_yolo-5]: process has died` | El detector falló al arrancar | Lee las líneas de error justo arriba; casi siempre es el modelo o Ultralytics (filas anteriores) |
| La línea `YOLO listo` muestra `incendio_yolo26n.pt` | Faltó `modelo_yolo:=` en el comando | Paso 9.2 |
| Hay cajas en el panel, pero el dron nunca va al fuego | Clases con otro nombre, o confianzas menores que 0.45 | Paso 8.3 o paso 12 |
| El panel no muestra cajas | Tu red no reconoce el fuego simulado o el umbral es alto | Revisor (paso 8), baja `confianza_yolo` (paso 12) y, si sigue igual, «Si detecta mal» |
| El dron va hacia los árboles | Tu red los toma por fuego | Sube los umbrales y reentrena con imágenes de la patrulla sin etiquetas |
| Todo va muy lento; `ros2 topic hz` da pocas imágenes por segundo | Sin GPU, o una red grande como `yolo11s` | Es normal: el tiempo simulado mantiene los resultados. Cierra otros programas o entrena `yolo11n.pt`, más ligero |
| Gazebo va muy lento en Windows con WSL2 | Gazebo dibuja con el procesador | Paso 7.5 |
| `git pull` se niega por cambios locales | Editaste archivos del repositorio | `git stash`, `git pull`, `git stash pop` |
| `Setting parameter failed: Wrong parameter type, expected 'Type.DOUBLE' got 'Type.INTEGER'` | Escribiste el número sin punto decimal | Escribe 1.0 en lugar de 1 (práctica 4) |
| `Node not found` con ros2 param o ros2 node info | El nodo no está corriendo o su nombre está mal escrito | Revisa el nombre con ros2 node list |
| `Could not determine the type for the passed topic` | Escuchas un tópico que todavía nadie publica | Agrega el tipo: ros2 topic echo /alerta\_incendio std\_msgs/msg/String |
| ros2 topic pub no mueve al dron | Con --once el mensaje se perdió antes de que el puente se conectara | Usa --times 3 (paso 13) |
| `rqt_graph` sale vacío | Se abrió antes de que arrancaran los nodos | Botón de recargar, a la izquierda de la lista de modos (práctica 2) |
| `qt_gui_main() found no plugin matching "rqt_graph.ros_graph.RosGraph"` | rqt todavía no conoce el plugin recién instalado | Ábrelo una vez con ros2 run rqt\_graph rqt\_graph --force-discover |

## Qué cambia respecto a los pasos 7 y 8 del manual de entrenamiento

El objetivo es el mismo, ver tu red detectar en la cámara de un dron; cambia que la cámara y el dron son simulados y que el dron vuela solo con lo que tu red ve.

| En el manual de entrenamiento | En ROS 2 y Gazebo | Por qué |
| --- | --- | --- |
| Webcam (`CAMARA = 0`) y receptor FPV (`CAMARA = 1`) | La cámara del dron simulado, tópico `/cuadrirotor/camara` | Se prueba sin dron real y sin riesgo |
| `listar_camaras.py` | `ros2 topic list` | Los tópicos son las fuentes de imagen disponibles |
| `deteccion_tiempo_real.py`, un solo programa | El nodo `detector_yolo`, que arranca `simulacion.launch.py` | En ROS 2 cada tarea es un nodo y otros nodos usan las detecciones |
| `RUTA_MODELO = r"C:\...\best.pt"` | `modelo_yolo:=~/ros2_ws/src/cuadrirotor_sim/yolo/modelo_equipo1.pt` | El launch le pasa la ruta al detector como parámetro |
| `CONFIANZA = 0.4` | `confianza_yolo:=` (0.35) y la confianza de la búsqueda (0.45) | Un umbral decide qué se dibuja y otro qué guía al dron |
| Fotos frente a la webcam | `scripts/probar_modelo.py` con 4 imágenes del simulador | Las mismas imágenes cada vez: sirven para comparar versiones |
| Ventana «Deteccion» | Panel «Detección YOLO» de Gazebo, o `rqt_image_view` | Mismas cajas y conteo, con el objetivo marcado |
| Tecla q para salir | Ctrl+C en la terminal del launch | Cierra Gazebo y todos los nodos |
| Una persona pilota y otra mira la pantalla | El dron vuela solo: `busqueda_incendio` sigue tus detecciones | La calidad de la red se mide en vuelo: si encuentra el fuego y con qué error |
| `capturar_imagenes.py` desde el receptor FPV | `scripts/grabar_camara.py` desde `/cuadrirotor/camara` | Para reentrenar con imágenes de la cámara con la que volará |
| Clases «rescatista» y «víctima» (ejemplo del video) | Clases `fuego` y `humo` | El mundo simulado es un incendio forestal |

## Archivos del repositorio y fuentes

| Archivo | Para qué sirve |
| --- | --- |
| `scripts/probar_modelo.py` | Revisa tu red sin Gazebo y renombra sus clases (paso 8) |
| `scripts/grabar_camara.py` | Guarda imágenes de la cámara del dron en vuelo («Si detecta mal») |
| `scripts/seguir_dron.py` | Hace que la vista 3D de Gazebo siga al dron (paso 9) |
| `scripts/alerta_incendio.py` | El nodo de ejemplo de la práctica 6 (paso 14) |
| `scripts/graficar_vuelo.py` | Grafica un vuelo grabado con ros2 bag (prácticas 3 y 5) |
| `cuadrirotor_sim/parametros_vivos.py` | Qué parámetros acepta en vivo cada nodo (práctica 4) |
| `yolo/imagenes_prueba/` | Las 4 imágenes de la cámara simulada que usa el revisor |
| `yolo/incendio_yolo26n.pt` | El modelo del profesor, el que se usa sin `modelo_yolo:=` |
| `launch/simulacion.launch.py` | Arranca Gazebo, el dron, el puente y los nodos según los argumentos (paso 9) |
| `config/parametros.yaml` | Parámetros de la misión, del control y umbrales de la búsqueda (paso 12) |
| `config/puente.yaml` | Qué tópicos cruzan entre Gazebo y ROS 2 |
| `cuadrirotor_sim/detector_yolo.py` | El nodo donde corre tu red |
| `cuadrirotor_sim/busqueda_incendio.py` | El nodo que decide el vuelo con tus detecciones (paso 11) |
| `docs/tutorial_modelo_yolo.md` | Versión corta de este manual dentro del repositorio |

Las rutas son relativas a `~/ros2_ws/src/cuadrirotor_sim`, salvo `docs/`, que está en `~/ros2_ws`.

Fuentes:

- Manual de entrenamiento de un detector YOLO para dron, pasos 1 a 8.
- [Repositorio Deteccion-basica-de-Incendio-con-ROS2-Gazebo-Ubuntu](https://github.com/jairoroke/Deteccion-basica-de-Incendio-con-ROS2-Gazebo-Ubuntu): código, comandos y salidas de este manual, probados en una simulación completa con un modelo de alumno.
- [ROS 2 Jazzy, instalación en Ubuntu (paquetes deb)](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html): comandos del paso 7.1.
