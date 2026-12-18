# FOSSbot-Project-ROS2

Project for the laboratory *Narzędzia i oprogramowanie dla systemów robotycznych*.

A ROS 2 Jazzy control interface for the FOSSBot (simulator from
[FOSSBotEduSim](https://github.com/LRMPUT/FOSSBotEduSim) or the real robot):

| Node | What it does | Topics |
| --- | --- | --- |
| `click_drive_node` | Window with the robot camera. Click above/below the centre to drive forward/back, left/right to turn. Right click, space or `s` stops, `q` quits. | sub `/camera/image_raw`, pub `/cmd_vel` |
| `gesture_node` | Webcam + MediaPipe hand landmarks. **Peace sign** spins the robot left, **shaka** spins it right, anything else stops it. | pub `/cmd_vel`, `/gesture` |
| `dashboard_node` | Live matplotlib dashboard: trajectory, velocity commands, LIDAR scan, current gesture and closest obstacle. | sub `/odom`, `/cmd_vel`, `/scan`, `/gesture` |

The control nodes publish on `/cmd_vel` only while they are actively driving
and send a single zero command when they stop, so the click and gesture
controls do not fight each other. Every node also stops the robot when it
exits.

> Status: written but not yet tested on a running simulator. The gesture
> rules have unit tests (`test/test_gestures.py`).

## Repository layout

```
FOSSbot-Project-ROS2/
├── docker-compose.yml          # 2 containers: simulator + control
├── docker/Dockerfile           # image for the control container
├── tools/webcam_stream.py      # optional: stream a webcam over HTTP
└── fossbot_control/            # ROS 2 package (ament_python)
    ├── fossbot_control/
    │   ├── click_drive_node.py
    │   ├── gesture_node.py
    │   └── dashboard_node.py
    ├── launch/fossbot_control_launch.py
    ├── models/                 # put hand_landmarker.task here (local runs)
    ├── requirements.txt        # pip: mediapipe, matplotlib
    ├── package.xml
    ├── setup.py
    └── test/
```

## Running with Docker Compose (lab PC or any Linux machine)

1. Build the lab simulator image once (as in Lab 05):
   ```bash
   git clone https://github.com/LRMPUT/FOSSBotEduSim.git
   cd FOSSBotEduSim && bash build_image.sh && cd ..
   ```
2. Allow the containers to open windows, then start both containers:
   ```bash
   cd FOSSbot-Project-ROS2
   xhost +local:
   USER_UID=$(id -u) USER_GID=$(id -g) docker compose up --build
   ```
   Gazebo, RViz2, the click-to-drive window, the gesture preview and the
   dashboard open.
3. Stop with `Ctrl+C`, then `docker compose down` and `xhost -local:`.

No webcam (`/dev/video0` missing)? Remove the `devices:` block of the
`control` service in `docker-compose.yml` and either start without gestures
or use a stream (see below).

## Running inside the lab container (without Compose)

```bash
# on the host
cp -r fossbot_control ~/FOSSBotEduSim/ws_fossbot/src/
cd ~/FOSSBotEduSim && bash start_container.sh      # or start_container_no_gpus.sh

# inside the container
pip install --break-system-packages -r src/fossbot_control/requirements.txt
curl -L -o src/fossbot_control/models/hand_landmarker.task \
  https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
colcon build --symlink-install --packages-select fossbot_control
source install/setup.bash
ros2 launch fossbot_control fossbot_control_launch.py use_sim:=true
```

Note: the start script needs `--device=/dev/video0` added to its `docker run`
for the gesture node to see the webcam.

## Launch arguments

| Argument | Default | Meaning |
| --- | --- | --- |
| `use_sim` | `false` | Also start the FOSSBotEduSim simulator |
| `world` | `simple_shapes.sdf` | Simulator world |
| `click` / `gesture` / `dashboard` | `true` | Start that node |
| `camera_source` | `0` (or `$CAMERA_SOURCE`) | Camera index or stream URL |
| `show_preview` | `true` | Show the gesture camera window |
| `cmd_vel_topic` | `/cmd_vel` | Where velocity commands go |

Each node also has its own parameters (speeds, topics, frame rate); see the
`declare_parameter` calls at the top of each node.

## Webcam from Windows (WSL)

WSL does not see the laptop webcam. Stream it from Windows instead:

```powershell
pip install opencv-python
python tools\webcam_stream.py --camera 0 --port 8080
```

and start with `CAMERA_SOURCE=http://localhost:8080/video` (needs WSL
mirrored networking: `networkingMode=mirrored` in `.wslconfig`).

## Tests

```bash
colcon test --packages-select fossbot_control
colcon test-result --verbose
```

Runs flake8, pep257 and the gesture unit tests.
