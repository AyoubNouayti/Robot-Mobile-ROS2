# Robot mobile ROS2

Robot mobile piloté depuis une IHM PyQt5. Le firmware tourne sur une carte STM32F411 avec FreeRTOS et micro-ROS. Un Raspberry Pi 4 héberge l'agent micro-ROS et le nœud de suivi caméra.

> **Robot :** n°10 · **ROS 2 :** Humble · **`ROS_DOMAIN_ID` :** `10`

## Architecture

```mermaid
flowchart LR
    subgraph PC["PC"]
        IHM["IHM PyQt5"]
    end

    subgraph RPI["Raspberry Pi 4"]
        ROS["Réseau ROS 2"]
        AGENT["Agent micro-ROS"]
        CAM["camera_tracking<br/>OpenCV + caméra"]
        ROS --- AGENT
        ROS --- CAM
    end

    subgraph MCU["STM32F411 · FreeRTOS"]
        MICROROS["microros_task"]
        CONTROL["robot_control_task<br/>PI vitesse · période 5 ms"]
        SENSORS["sensor_data_collector_task"]
        ANALYZER["data_analyzer_task"]
        DISPLAY["displayTask"]
    end

    subgraph HW["Capteurs et actionneurs"]
        ENCODERS["Encodeurs"]
        IR["Capteurs IR"]
        VL53["VL53L0X"]
        MOTORS["Moteurs gauche/droit"]
        LCD["Écran LCD"]
    end

    IHM <-->|"Wi-Fi · ROS 2"| ROS
    AGENT <-->|"UART · 115200 bauds"| MICROROS

    IHM -->|"/command/mode · /command/move"| AGENT
    IHM -->|"/command/tracking_color · /command/hsv"| CAM
    CAM -->|"/camera/src_xy"| AGENT
    CAM -->|"/camera/src_frame · /camera/processed_frame"| IHM
    AGENT -->|"/sensor/* · /diagnostic/*"| IHM

    ENCODERS -->|Timers| CONTROL
    IR -->|ADC| CONTROL
    VL53 -->|I2C| SENSORS
    CONTROL -->|PWM| MOTORS
    SENSORS -->|xNewDataSem| ANALYZER
    SENSORS -->|xPubMutex| MICROROS
    ANALYZER -->|xPubMutex| MICROROS
    DISPLAY -->|I2C partagé| LCD
    SENSORS -->|I2C partagé| LCD
    CONTROL -.->|vitesses et état| DISPLAY
```

### Flux de communication

1. L'IHM publie les commandes dans ROS 2. Le réseau Wi-Fi relie le PC au Raspberry Pi.
2. `camera_tracking` reçoit la couleur ou les seuils HSV, traite les images, puis publie les coordonnées de la cible.
3. L'agent micro-ROS fait le pont entre ROS 2 et le STM32 par UART.
4. Le STM32 applique la logique de déplacement et le PI localement ; les mesures et diagnostics reviennent à l'IHM par les topics ROS 2.

Les nœuds doivent utiliser le même `ROS_DOMAIN_ID`. Les messages de contrôle sont des `std_msgs/String` ; les images sont des `sensor_msgs/Image`.

## Modes du robot

| Mode | Fonctionnement |
|---|---|
| **0 · Manuel** | L'IHM commande la direction et la vitesse. Le robot bloque l'avance si les IR détectent un obstacle et bloque le recul si le VL53 détecte un obstacle. |
| **1 · Aléatoire** | Le robot alterne avance et rotations de durées aléatoires. En cas d'obstacle devant, il recule si possible, puis tourne. |
| **2 · Suivi caméra** | Le robot suit le barycentre de la couleur choisie. Il s'arrête si la cible est perdue, si la caméra n'envoie plus de coordonnées pendant 500 ms ou si un obstacle avant est détecté. |

L'arrêt d'urgence `s` fonctionne dans tous les modes et ramène le robot en mode manuel.

## Topics ROS 2

| Topic | Type | Émetteur → récepteur | Contenu |
|---|---|---|---|
| `/command/mode` | `String` | IHM → STM32 | `0`, `1` ou `2` |
| `/command/move` | `String` | IHM → STM32 | `f500`, `b500`, `l500`, `r500`, `v500`, `s` ou `c` |
| `/command/tracking_color` | `String` | IHM → Raspberry Pi | `Rouge`, `Vert`, `Bleu`, `Jaune`, `Magenta`, `Cyan` |
| `/command/hsv` | `String` | IHM → Raspberry Pi | `hmin,smin,vmin,hmax,smax,vmax` (H : 0–179) |
| `/camera/src_xy` | `String` | Raspberry Pi → STM32 et IHM | `cx,cy`, ou `0,0` si aucune cible |
| `/camera/src_frame` | `Image` | Raspberry Pi → IHM | Image caméra brute (320 × 240) |
| `/camera/processed_frame` | `Image` | Raspberry Pi → IHM | Image traitée, masque couleur et barycentre |
| `/sensor/motor_speed` | `String` (10 Hz) | STM32 → IHM | `speed=#N,consigne=#N` |
| `/sensor/receive_obstacle` | `String` (10 Hz) | STM32 → IHM | `front_obstacle=#0/1,rear_obstacle=#0/1` |
| `/diagnostic/sensor_data` | `String` (5 Hz) | STM32 → IHM | Distance, valeurs IR, vitesses et horodatage |
| `/diagnostic/analysis` | `String` | STM32 → IHM | Alertes et analyses |

## Firmware STM32 — tâches FreeRTOS

| Tâche | Priorité | Période / déclenchement | Rôle |
|---|---:|---|---|
| `robot_control_task` | 28 | 5 ms | Lit les encodeurs et les IR, gère les modes et asservit les deux vitesses par PI. |
| `sensor_data_collector_task` | 27 | 50 ms | Lit le VL53, met à jour les mesures partagées et signale les nouvelles données. |
| `microros_task` | 25 | Environ 10 ms | Seule tâche qui exécute les callbacks et publie avec micro-ROS. |
| `data_analyzer_task` | 24 | Sémaphore ; analyse toutes les 2 s | Analyse les mesures, prépare les alertes et transmet la courbe enregistrée. |
| `displayTask` | 23 | 200 ms | Affiche le mode et l'état sur le LCD. |

### Synchronisation

- `xDataMutex` protège les mesures et vitesses partagées.
- `xI2CMutex` arbitre l'accès au bus I2C, partagé par le VL53 et le LCD.
- `xNewDataSem` signale les nouvelles mesures du collecteur à l'analyseur.
- `xPubMutex` protège les tampons de messages préparés par les tâches avant leur publication par `microros_task`.

### Asservissement des moteurs

Chaque roue a sa propre boucle PI exécutée toutes les 5 ms : la vitesse mesurée par l'encodeur est comparée à la consigne, puis le correcteur ajuste le PWM. La valeur PWM 100 correspond au repos ; la commande est limitée à l'intervalle `[10, 190]` avec une intégration conditionnelle anti-windup.

Paramètres firmware documentés dans `main.c` : `Kp = 0.01`, `Te = 5 ms`, `tau = 40 ms`, `Ti = 0.1 × tau`.

## Lancement

Prérequis : PC Ubuntu 22.04 avec ROS 2 Humble, STM32CubeIDE, Raspberry Pi configuré et connecté au réseau du robot.

### 1. Réseau ROS 2

Définir `ROS_DOMAIN_ID=10` dans l'environnement du PC et du Raspberry Pi.

```bash
export ROS_DOMAIN_ID=10
```

### 2. Firmware STM32

1. Ouvrir `WORKSPACE_F411_uROS` dans STM32CubeIDE.
2. Importer le projet `base_robot`.
3. Construire et flasher le firmware sur la Nucleo.
4. Pour le diagnostic série : `screen /dev/ttyACM0 115200`.

> Ne pas régénérer le code avec CubeMX (`.ioc`) sans sauvegarder les réglages personnalisés : cela peut écraser la configuration FreeRTOS, notamment le heap.

### 3. Agent micro-ROS (Raspberry Pi)

```bash
cd ~/microros_ws
source install/setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```

Après le démarrage de l'agent, réinitialiser la Nucleo si nécessaire. Le firmware réessaie de joindre l'agent tant qu'il n'est pas disponible.

Vérifier la communication :

```bash
ros2 topic list
ros2 topic echo /sensor/receive_obstacle
ros2 topic pub --once /command/move std_msgs/msg/String "data: 'f300'"
ros2 topic pub --once /command/move std_msgs/msg/String "data: 's'"
```

### 4. Nœud caméra (Raspberry Pi)

Copier `ros2_ws/src/camera_tracking` sur le Raspberry Pi, puis :

```bash
cd ~/ros2_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --packages-select camera_tracking
source install/setup.bash
ros2 run camera_tracking camera_tracking
```

Paramètres possibles : `--ros-args -p device:=0 -p period_ms:=50`.

### 5. IHM (PC)

```bash
cd ros2_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --packages-select py_ihm
source install/setup.bash
ros2 run py_ihm ihm_ros2
```

L'IHM envoie le mode manuel et la consigne initiale environ 1,5 s après son lancement, pour laisser le temps à ROS 2 de découvrir les nœuds.

## Enregistrement d'une courbe de vitesse

1. Ouvrir le terminal série STM32 à 115200 bauds.
2. Dans l'IHM, sélectionner le mode manuel et cliquer sur **Enregistrer courbe vitesse**.
3. Appuyer sur **Avancer**.
4. Récupérer les 200 points (1 s à 5 ms) entre `CURVE_BEGIN` et `CURVE_END`. Chaque ligne contient `i,consigne,speedL,speedR`.

## Paramètres principaux

| Paramètre | Emplacement | Valeur |
|---|---|---|
| `ROS_DOMAIN_ID` | Firmware et environnement ROS 2 | `10` |
| Seuil IR / seuil VL53 | `main.c` | `2000` / `200 mm` |
| Résolution caméra | `main.c`, `camera_tracking.cpp` | `320 × 240 px` |
| Zone morte du suivi | `main.c` | `40 px` de chaque côté du centre |
| Timeout caméra | `main.c` | `500 ms` |
| PI vitesse | `main.c` | `Kp = 0.01`, `Te = 5 ms`, anti-windup |
| Diamètre de roue utilisé par l'IHM | `py_ihm.py` | `0.098 m` |
