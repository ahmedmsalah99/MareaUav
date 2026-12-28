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

# Ubuntu 22.04's CMake 3.22 fails at random under arm64 emulation: find_library() misses
# libraries that are there ("... exports the library 'rcutils' which couldn't be found").
# 3.28 doesn't; pip puts it in /usr/local/bin, ahead of the system one.
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip \
    && pip3 install --no-cache-dir cmake==3.28.4 \
    && rm -rf /var/lib/apt/lists/*

# ros-humble-apriltag puts its library in lib/aarch64-linux-gnu, but its apriltag.pc says
# lib/, so linking fails with "cannot find -lapriltag". Make it findable where .pc says.
RUN ln -sf aarch64-linux-gnu/libapriltag.so /opt/ros/humble/lib/libapriltag.so
