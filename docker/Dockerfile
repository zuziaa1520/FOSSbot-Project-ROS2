# Image for the project's control nodes (click-to-drive, gestures, dashboard).
# The simulator runs in a second container from the lab's ros2_fossbot_edu
# image, see docker-compose.yml.

# Official ROS 2 Jazzy desktop image, same ROS version as FOSSBotEduSim
FROM osrf/ros:jazzy-desktop

# System packages:
#   python3-pip      - to install MediaPipe
#   python3-tk       - GUI backend for the matplotlib dashboard
#   libegl1, libgles2 - needed by the MediaPipe native library
#   curl             - to download the MediaPipe model
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-tk \
    libegl1 \
    libgles2 \
    libgl1 \
    curl \
    && rm -rf /var/lib/apt/lists/*

# Python libraries first, in their own layer, so Docker can cache them.
# Ubuntu 24.04 protects the system Python, hence --break-system-packages
# (fine inside a container that only runs this project).
COPY fossbot_control/requirements.txt /tmp/requirements.txt
RUN pip install --no-cache-dir --break-system-packages -r /tmp/requirements.txt

# MediaPipe hand landmarker model, used by gesture_node
RUN mkdir -p /opt/models && \
    curl -L -o /opt/models/hand_landmarker.task \
    https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
ENV GESTURE_MODEL_PATH=/opt/models/hand_landmarker.task

# Non-root user with the host user's ID, like in FOSSBotEduSim, so X11
# access works the same way for both containers
ARG USERNAME=fossbot
ARG USER_UID=1000
ARG USER_GID=1000
RUN (userdel -r ubuntu 2>/dev/null || true) && \
    (getent group $USER_GID || groupadd -g $USER_GID $USERNAME) && \
    useradd -m -s /bin/bash -u $USER_UID -g $USER_GID -G video $USERNAME

SHELL ["/bin/bash", "-c"]

# Copy the package into a workspace and build it
COPY --chown=$USER_UID:$USER_GID fossbot_control /ws/src/fossbot_control
USER $USERNAME
WORKDIR /ws
RUN source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

# Source ROS 2 and the workspace in every interactive shell
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && \
    echo "source /ws/install/setup.bash" >> ~/.bashrc

# Same discovery setting as the simulator image, so the two containers
# (both on the host network) see each other but not other lab PCs
ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Default command: start all control nodes
CMD ["bash", "-c", "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && ros2 launch fossbot_control fossbot_control_launch.py"]
