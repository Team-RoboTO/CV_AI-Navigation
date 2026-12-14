# Demo fiera: SOLO detection + RViz2

## Prerequisiti
- ROS 2 + `rviz2`, `vision_msgs`, `cv_bridge`, build di `autoaim`.
- GPU NVIDIA / CUDA / TensorRT compatibili con il file `.engine`.
- ZED SDK + `pyzed` + `pycuda` per la camera ZED.
- Per RealSense serve anche il pacchetto **separato** `autoaim_realsense` (non e' presente in questo ZIP).
- La telecamera deve essere collegata e accessibile dalla stessa macchina/container che esegue il detector.

## Avvio
Copia `autoaim/` nella cartella `src/` del workspace ROS 2, poi:

```bash
cd ~/ros2_ws   # modifica se il tuo workspace si trova altrove
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select autoaim --symlink-install
source install/setup.bash
```

Telecamera ZED:

```bash
ros2 launch autoaim demo.launch.py camera:=zed engine_path:=/PERCORSO/AL/MODELLO.engine
```

Telecamera RealSense (richiede `autoaim_realsense` installato):

```bash
ros2 launch autoaim demo.launch.py camera:=realsense engine_path:=/PERCORSO/AL/MODELLO.engine
```

Per luci variabili in fiera, la demo imposta `auto_exposure:=true` su entrambe le camere (configurabile via launch).

Il launch avvia **solo detector, viewer e RViz2**. Non avvia `autoaim_node`, `turret_yaw_mux` o `serial_bridge`.

Se RViz2 non puo' partire nel container, usa `rviz:=false` e apri RViz2 sul desktop con la configurazione
`ros2 run rviz2 rviz2 -d $(ros2 pkg prefix autoaim)/share/autoaim/rviz/demo.rviz`
(assicurati che il discovery ROS 2 tra host e container sia attivo).

## Topic utili
- `/detector/armors` — bbox numeriche, `vision_msgs/msg/Detection2DArray`
- `/detector/armors_keypoints` — 4 vertici armor
- `/yolo/debug_image` — immagini non annotate
- `/tracker/debug_image` — **immagini con bbox gialle e keypoint magenta**, da mostrare in RViz2

Controllo:

```bash
ros2 topic list | grep -E 'detector/armors|debug_image'
ros2 topic hz /detector/armors
ros2 topic hz /tracker/debug_image
```

`debug_every:=4` e' il default della demo: a 120 fps teorici della ZED pubblica l'immagine ogni 4 frame.
Per piu' fluidita', se la GPU/CPU lo consentono, imposta `debug_every:=2` o `:=1`.

Nota: il modello e' progettato per riconoscere le *armor plate* RoboMaster, non l'intero robot.
