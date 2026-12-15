#!/usr/bin/env bash
# Reproducible build script for Melfield Autopilot v2 Betaflight 2026.6.2 firmware (DAKEFPVF722).
# Produces BOTH Matek 3901-L0X (default) and MicoAir MTF-01 (.hex) variants inside Docker.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PATCH_DIR="${SCRIPT_DIR}/patches"
OUT_DIR="${SCRIPT_DIR}/build"
WORK_DIR="${1:-/tmp/bf-melfield-build}"

OPTIONS="CLOUD_BUILD USE_ACC_SPI_MPU6500 USE_ACRO_TRAINER USE_ALTITUDE_HOLD USE_DSHOT USE_GPS USE_GPS_PLUS_CODES USE_GYRO_SPI_MPU6500 USE_LED_STRIP USE_MAG USE_OPTICALFLOW USE_OSD USE_OSD_HD USE_OSD_SD USE_PINIO USE_POSITION_HOLD USE_RANGEFINDER USE_SERIALRX USE_SERIALRX_CRSF USE_TELEMETRY USE_TELEMETRY_CRSF USE_VTX"

mkdir -p "${OUT_DIR}"

if [ ! -d "${WORK_DIR}/betaflight/.git" ]; then
    mkdir -p "${WORK_DIR}"
    git clone --depth 1 --branch 2026.6.2 https://github.com/betaflight/betaflight.git "${WORK_DIR}/betaflight"
    git clone --depth 1 https://github.com/betaflight/config.git "${WORK_DIR}/betaflight/src/config"
    git clone --depth 1 https://github.com/dronecan/libcanard.git "${WORK_DIR}/betaflight/lib/modules/dronecan/libcanard"
fi

cd "${WORK_DIR}/betaflight"
git checkout -f 2026.6.2
git clean -fd src/main/flight/melfield || true

for p in "${PATCH_DIR}"/0*.patch; do
    echo "Applying $(basename "$p")..."
    git apply "$p"
done

GCC_VER="$(arm-none-eabi-gcc -dumpversion)"
echo "Building DAKEFPVF722 (Matek 3901-L0X) with arm-none-eabi-gcc ${GCC_VER}..."
make clean CONFIG=DAKEFPVF722 GCC_REQUIRED_VERSION="${GCC_VER}" || true
make -j"$(nproc)" CONFIG=DAKEFPVF722 GCC_REQUIRED_VERSION="${GCC_VER}" OPTIONS="${OPTIONS}"
cp obj/betaflight_2026.6.2_STM32F722_DAKEFPVF722.hex "${OUT_DIR}/betaflight_2026.6.2_DAKEFPVF722_melfield_ap_v2_matek3901.hex"

echo "Building DAKEFPVF722 (MicoAir MTF-01) with arm-none-eabi-gcc ${GCC_VER}..."
make clean CONFIG=DAKEFPVF722 GCC_REQUIRED_VERSION="${GCC_VER}" || true
make -j"$(nproc)" CONFIG=DAKEFPVF722 GCC_REQUIRED_VERSION="${GCC_VER}" OPTIONS="${OPTIONS}" EXTRA_FLAGS="-DMELFIELD_SENSOR_MTF01=1"
cp obj/betaflight_2026.6.2_STM32F722_DAKEFPVF722.hex "${OUT_DIR}/betaflight_2026.6.2_DAKEFPVF722_melfield_ap_v2_mtf01.hex"

sha256sum "${OUT_DIR}"/*.hex > "${OUT_DIR}/SHA256SUMS.txt"
cat "${OUT_DIR}/SHA256SUMS.txt"
