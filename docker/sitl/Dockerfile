FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive GZ_VERSION=harmonic
RUN apt-get update && apt-get install -y --no-install-recommends \
    curl gnupg lsb-release build-essential cmake ninja-build git pkg-config \
    python3-pip python3-dev python3-colcon-common-extensions python3-empy \
    python3-jinja2 python3-yaml python3-packaging python3-jsonschema python3-toml \
    libeigen3-dev libasio-dev libtinyxml2-dev libssl-dev libxml2-utils \
    protobuf-compiler libprotobuf-dev libunwind-dev iproute2 procps \
    ros-humble-eigen3-cmake-module ros-humble-gps-msgs \
    ros-humble-rosbag2-storage-default-plugins ros-humble-rosbag2-storage-mcap \
    ros-humble-vision-msgs ros-humble-actuator-msgs ros-humble-tf2-msgs \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends gz-harmonic \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir \
    numpy==1.26.4 opencv-contrib-python-headless==4.10.0.84 \
    empy==3.3.4 pyros-genmsg kconfiglib jsonschema jinja2 packaging \
    toml future lxml pymavlink pyserial pyyaml
ARG XRCE_AGENT_VERSION=v2.4.3
RUN git clone --depth 1 --branch "$XRCE_AGENT_VERSION" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce-agent \
    && cmake -S /tmp/xrce-agent -B /tmp/xrce-agent/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/xrce-agent/build --parallel 4 \
    && cmake --install /tmp/xrce-agent/build && ldconfig && rm -rf /tmp/xrce-agent
RUN python3 -m pip install --no-cache-dir colcon-override-check
RUN apt-get update && apt-get install -y --no-install-recommends libopencv-dev \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir cerberus psutil pkgconfig pyulog sympy pycryptodome
WORKDIR /workspace
CMD ["bash"]
