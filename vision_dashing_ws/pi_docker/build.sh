#!/usr/bin/env bash
# Build the workspace for the Raspberry Pi (arm64) on a PC, in Docker.
#
#   ./pi_docker/build.sh                                   # every package the Pi needs
#   ./pi_docker/build.sh --packages-select guidance_system # one package
#
# Output: pi_out/install (copy it to the Pi). pi_out/build is kept, so the next run
# only recompiles what changed.
# M2M_MODE=3 (or 0) is a simulation build for Pi-in-the-loop (docs/hitl.md): it goes to
# pi_out/build_sim and pi_out/install_sim, so it never replaces the flight build.
# Settings: M2M_MODE (default 1 = mocap lab, 2 = sea), JOBS (compilers per package,
# default 2), WORKERS (packages in parallel, default 2), BASE_IMAGE.
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PI_WS=/home/pi/MareaUav/vision_dashing_ws   # must match the Pi: install/ holds absolute paths
IMAGE=marea-pi-build

[ -f "$WS/src/px4_msgs/package.xml" ] || { echo "px4_msgs is empty: git submodule update --init"; exit 1; }

# Lets an x86 PC run arm64 programs (QEMU). Needed once per boot.
if [ "$(uname -m)" != aarch64 ] && [ ! -e /proc/sys/fs/binfmt_misc/qemu-aarch64 ]; then
    docker run --privileged --rm tonistiigi/binfmt --install arm64
fi

docker build --platform linux/arm64 ${BASE_IMAGE:+--build-arg BASE_IMAGE="$BASE_IMAGE"} \
    -t "$IMAGE" "$WS/pi_docker"

mkdir -p "$WS/pi_out/src"
touch "$WS/pi_out/COLCON_IGNORE"   # a colcon build on the PC must not look in here

# The sonar driver is chosen at build time, so sim and flight builds must not mix.
case "${M2M_MODE:-1}" in
    0|3) SUFFIX=_sim ;;
    *)   SUFFIX= ;;
esac

# guidance_system's StateMachine and miniPID libraries write to src/guidance_system/build.
# The source is mounted read-only, so that folder gets its own output folder in pi_out.
mkdir -p "$WS/src/guidance_system/build" "$WS/pi_out/guidance_libs$SUFFIX"

docker run --rm --platform linux/arm64 --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -e M2M_MODE="${M2M_MODE:-1}" -e MAKEFLAGS="-j${JOBS:-2}" -e WORKERS="${WORKERS:-2}" -e SUFFIX="$SUFFIX" \
    -v "$WS/pi_out:$PI_WS" -v "$WS/src:$PI_WS/src:ro" \
    -v "$WS/pi_out/guidance_libs$SUFFIX:$PI_WS/src/guidance_system/build" -w "$PI_WS" "$IMAGE" \
    bash -c 'source /opt/ros/humble/setup.bash && colcon build \
        --base-paths src --build-base "build$SUFFIX" --install-base "install$SUFFIX" \
        --parallel-workers "$WORKERS" --event-handlers status- console_direct+ \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        --packages-skip landingplat payload "$@"' _ "$@"
