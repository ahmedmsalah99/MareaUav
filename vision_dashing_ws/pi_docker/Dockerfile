# arm64 build environment matching the Raspberry Pi (Ubuntu 22.04, ROS 2 Humble).
# Only builds the workspace; it does not run it. Packages follow docs/pi_setup.md.
ARG BASE_IMAGE=ros:humble-ros-base-jammy
FROM ${BASE_IMAGE}

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential fakeroot git gettext-base pkg-config python3-colcon-common-extensions \
        libeigen3-dev libopencv-dev libssl-dev libyaml-cpp-dev \
        ros-humble-apriltag ros-humble-class-loader ros-humble-eigen3-cmake-module \
        ros-humble-tf2-ros ros-humble-tf2-msgs ros-humble-yaml-cpp-vendor \
    && rm -rf /var/lib/apt/lists/*

# wiringPi (sonar driver, M2M_MODE 1/2), built the same way as on the Pi.
ARG WIRINGPI_REF=v3.20
RUN git clone --depth 1 -b ${WIRINGPI_REF} https://github.com/WiringPi/WiringPi.git /tmp/WiringPi \
    && cd /tmp/WiringPi && ./build debian \
    && apt-get install -y ./debian-template/wiringpi_*.deb \
    && rm -rf /tmp/WiringPi
