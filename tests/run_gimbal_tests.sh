#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out=build/host_tests
mkdir -p "$out"
xr=Middlewares/Third_Party/LibXR
flags=(-std=c++20 -I. -ISysID/tools/gimbal_tune/legacy -pthread -Wall -Wextra -Werror)
run() {
  local source=$1 name=$2
  shift 2
  "${CXX:-g++}" "${flags[@]}" "$source" "$@" -o "$out/$name"
  "$out/$name"
  echo "PASS $name" >&2
}

# Build without LibXR so accidental MBC dependencies fail here.
run SysID/tests/gimbal/gimbal_mbc_test.cpp gimbal_mbc
flags+=(-DLIBXR_DEFAULT_SCALAR=double -I"$xr/src/core" -I"$xr/src/utils")
for check in guard kinematics; do
  run "SysID/tests/gimbal/gimbal_${check}_test.cpp" "gimbal_$check"
  run "SysID/tests/gimbal/gimbal_${check}_test.cpp" "auto_gimbal_$check" -DTEST_AUTO_GIMBAL
done
for check in ident trajectory telemetry tune_param; do
  run "SysID/tests/gimbal/gimbal_${check}_test.cpp" "gimbal_$check"
done
run Modules/FHU-RoboMaster/Gimbal/tests/imu_startup_test.cpp gimbal_startup
run Modules/xiaoshuaijie/AutoGimbal/tests/control_test.cpp auto_gimbal_control

# Supply only transport stubs. The tests use LibXR PID, angles, timestamps and Motor.
stubs=$out/gimbal_stubs
mkdir -p "$stubs"
for header in CMD Referee event logger thread timebase; do
  printf '#include "gimbal_host.hpp"\n' > "$stubs/$header.hpp"
done
flags+=(-fno-access-control -ISysID/tests/gimbal -I"$stubs" -I"$xr/src/core/assert"
        -isystem "$xr/lib/Eigen" -IModules/FHU-RoboMaster/Motor)
run SysID/tests/gimbal/gimbal_controller_test.cpp gimbal_controller \
    -IModules/FHU-RoboMaster/Gimbal > "$out/gimbal_controller.log"
run SysID/tests/gimbal/gimbal_controller_test.cpp auto_gimbal_controller -DTEST_AUTO_GIMBAL \
    -IModules/xiaoshuaijie/AutoGimbal > "$out/auto_gimbal_controller.log"

# First run is dual PID. The last requests MBC with invalid inertias.
samples=$(wc -l < "$out/gimbal_controller.log")
head -n "$samples" "$out/auto_gimbal_controller.log" | diff -u "$out/gimbal_controller.log" -
tail -n "$samples" "$out/auto_gimbal_controller.log" | diff -u "$out/gimbal_controller.log" -
if [[ -n "${GIMBAL_BASELINE:-}" ]]; then
  run SysID/tests/gimbal/gimbal_controller_test.cpp original_gimbal -DORIGINAL_GIMBAL \
      -I"$GIMBAL_BASELINE" > "$out/original_gimbal.log"
  diff -u "$out/original_gimbal.log" "$out/gimbal_controller.log"
fi
echo "PASS controller tracking, mode changes, feedback faults and axis selection"
