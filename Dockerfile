# Primeira app de Veículos Autónomos (ROS 2 Jazzy)
# Quando a imagem base dos docentes estiver publicada, basta trocar o BASE_IMAGE:
# docker compose build --build-arg BASE_IMAGE=<imagem-base-do-repositorio-comum>

ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-c"]

# Tudo o que a app precisa é instalado aqui.
# Se não está no Dockerfile, não existe.

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-velodyne \
    ros-jazzy-v4l2-camera \
    ros-jazzy-rviz2 \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-xacro \
    ros-jazzy-tf2-ros \
    ros-jazzy-rclpy \
    ros-jazzy-sensor-msgs \
    ros-jazzy-std-msgs \
    ros-jazzy-geometry-msgs \
    ros-jazzy-sensor-msgs-py \
    python3-numpy \
    python3-sklearn \
    python3-pip \
    python3-venv \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*

# Ambiente virtual Python com acesso às bibliotecas ROS 2
RUN python3 -m venv --system-site-packages /opt/venv

# Instalação do Open3D para odometria LiDAR
RUN /opt/venv/bin/python -m pip install --no-cache-dir \
    "numpy<2" \
    open3d

# Workspace ROS 2 com o(s) pacote(s) do grupo
WORKDIR /ws
COPY src/ src/
RUN source /opt/ros/jazzy/setup.bash && colcon build --symlink-install

# Entrypoint: carrega o ROS 2 e o workspace antes de qualquer comando
# (e o .bashrc faz o mesmo nas shells abertas com "docker compose exec ... bash")

RUN printf '%s\n' \
    '#!/bin/bash' \
    'set -e' \
    'source /opt/ros/jazzy/setup.bash' \
    'source /ws/install/setup.bash' \
    'exec "$@"' \
    > /entrypoint.sh \
    && chmod +x /entrypoint.sh \
    && printf '%s\n' \
    'source /opt/ros/jazzy/setup.bash' \
    'source /ws/install/setup.bash' \
    >> /root/.bashrc

ENTRYPOINT ["/entrypoint.sh"]

CMD ["bash"]