#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
sdk="${ORBBEC_OPENNI_SDK:-$root/.cache/astra-openni/sdk}"
source_file="$root/src/drivers/depth_camera_demo/astra_viewer.cpp"
binary="$root/.cache/astra-openni/astra_viewer"

if [[ ! -f "$sdk/Include/OpenNI.h" || ! -f "$sdk/libs/libOpenNI2.so" ||
      ! -f "$sdk/libs/OpenNI2/Drivers/liborbbec.so" ]]; then
  echo "Orbbec OpenNI SDK is missing. See src/drivers/depth_camera_demo/README.md." >&2
  exit 1
fi
if ! pkg-config --exists opencv4; then
  echo "OpenCV development files are missing. Install libopencv-dev." >&2
  exit 1
fi

mkdir -p "$(dirname "$binary")"
read -r -a opencv_flags <<< "$(pkg-config --cflags --libs opencv4)"
c++ -std=c++17 -O2 -Wall -Wextra -isystem "$sdk/Include" "$source_file" \
  -L"$sdk/libs" -lOpenNI2 "${opencv_flags[@]}" -o "$binary"
if [[ "${1:-}" == --compare-filters ]]; then
  if (( $# != 1 )); then
    echo "Usage: $0 --compare-filters" >&2
    exit 2
  fi
  comparison="$(mktemp -d)"
  trap 'rm -rf -- "$comparison"' EXIT
  for filter in 0 2; do
    mode_dir="$comparison/$filter"
    cp -RL "$sdk/libs" "$mode_dir"
    ini="$mode_dir/OpenNI2/Drivers/orbbec.ini"
    if ! grep -qE '^[[:space:]]*SoftFilter[[:space:]]*=' "$ini"; then
      echo "No active SoftFilter setting found in $ini" >&2
      exit 1
    fi
    sed -i -E "s/^[[:space:]]*SoftFilter[[:space:]]*=.*/SoftFilter=$filter/" "$ini"
    echo "Capturing SoftFilter=$filter. Keep the camera and scene still."
    LD_LIBRARY_PATH="$mode_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
      OPENNI2_DRIVERS_PATH="$mode_dir/OpenNI2/Drivers" \
      "$binary" --capture-depth "$comparison/$filter.png"
  done
  export LD_LIBRARY_PATH="$sdk/libs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  "$binary" --show-comparison "$comparison/0.png" "$comparison/2.png"
  exit
fi
export LD_LIBRARY_PATH="$sdk/libs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OPENNI2_DRIVERS_PATH="$sdk/libs/OpenNI2/Drivers"
exec "$binary" "$@"
