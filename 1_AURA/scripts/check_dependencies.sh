#!/usr/bin/env bash
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_BIN="${PX4_BIN:-$PX4_DIR/build/px4_sitl_default/bin/px4}"

for command_name in ros2 gz MicroXRCEAgent python3; do
  if ! command -v "$command_name" >/dev/null 2>&1; then
    echo "Missing command: $command_name" >&2
    exit 2
  fi
done

python3 - <<'PY'
import numpy
import yaml
print("Python dependencies: OK")
PY

if [[ ! -x "$PX4_BIN" ]]; then
  echo "Missing PX4 binary: $PX4_BIN" >&2
  echo "Build PX4 SITL first: cd $PX4_DIR && make px4_sitl_default" >&2
  exit 3
fi

if ! ros2 interface show px4_msgs/msg/SensorCombined >/dev/null 2>&1; then
  echo "px4_msgs/msg/SensorCombined is invalid in this terminal." >&2
  echo "Build px4_msgs and source the workspace again." >&2
  exit 4
fi


for interface in \
  px4_msgs/msg/ControlAllocatorStatus \
  px4_msgs/msg/ActuatorMotors \
  px4_msgs/msg/VehicleThrustSetpoint \
  px4_msgs/msg/VehicleTorqueSetpoint \
  px4_msgs/msg/BatteryStatus; do
  if ! ros2 interface show "$interface" >/dev/null 2>&1; then
    echo "Required actuator telemetry interface missing: $interface" >&2
    exit 13
  fi
done

dds_file="$PX4_DIR/src/modules/uxrce_dds_client/dds_topics.yaml"
if [[ ! -f "$dds_file" ]]; then
  echo "Missing PX4 DDS topics file: $dds_file" >&2
  exit 14
fi
for topic in \
  /fmu/out/control_allocator_status \
  /fmu/out/actuator_motors \
  /fmu/out/vehicle_thrust_setpoint \
  /fmu/out/vehicle_torque_setpoint \
  /fmu/out/battery_status; do
  if ! grep -q "$topic" "$dds_file"; then
    echo "PX4 DDS publication missing: $topic" >&2
    echo "Run: ros2 run aura_data_acquisition enable_px4_actuator_telemetry.sh" >&2
    exit 15
  fi
done

if ! ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1; then
  echo "ROS package ros_gz_bridge is missing." >&2
  exit 5
fi

if ! ros2 interface show ros_gz_interfaces/msg/EntityWrench >/dev/null 2>&1; then
  echo "ros_gz_interfaces/msg/EntityWrench is missing." >&2
  exit 6
fi

rcs_file="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/rcS"
if [[ ! -f "$rcs_file" ]]; then
  echo "Missing PX4 startup script: $rcs_file" >&2
  exit 7
fi

if grep -q '"PX4_PARAM_"' "$rcs_file"; then
  parameter_override_method="PX4_PARAM environment"
elif grep -Eq '(^|[[:space:]])\.[[:space:]]+([^[:space:]]*/)?px4-rc\.params([[:space:]]|$)' "$rcs_file"; then
  parameter_override_method="per-instance px4-rc.params"
else
  echo "This PX4 rcS exposes neither PX4_PARAM_<name> overrides nor px4-rc.params." >&2
  exit 8
fi
echo "PX4 parameter override method: $parameter_override_method"

# PX4 main/newer trees may keep the Gazebo system plugins in server.config,
# while release/1.15 declares them directly in the world SDF.  Accept either
# layout and validate the file that actually owns the server plugin list.
server_config="$PX4_DIR/src/modules/simulation/gz_bridge/server.config"
default_world="$PX4_DIR/Tools/simulation/gz/worlds/default.sdf"
if [[ -f "$server_config" ]]; then
  plugin_config="$server_config"
elif [[ -f "$default_world" ]]; then
  plugin_config="$default_world"
else
  echo "Missing PX4 Gazebo plugin configuration." >&2
  echo "Checked: $server_config" >&2
  echo "Checked: $default_world" >&2
  exit 9
fi

for token in \
  gz-sim-imu-system \
  gz-sim-physics-system \
  gz-sim-apply-link-wrench-system; do
  if ! grep -q "$token" "$plugin_config"; then
    echo "PX4 Gazebo plugin configuration is missing: $token ($plugin_config)" >&2
    exit 10
  fi
done

model_root="$PX4_DIR/Tools/simulation/gz/models"
if [[ ! -d "$model_root/sparrow_6cam" || ! -d "$model_root/sparrow_6cam_base" ]]; then
  echo "PX4 Sparrow model is not installed under: $model_root" >&2
  echo "Run: ros2 run aura_data_acquisition install_sparrow_model.sh" >&2
  exit 11
fi

# Validate the physical mass, mesh and include contract from the exact SDF that
# Gazebo will load.  The requested 2.3 kg is the total, including rotor links.
python3 - "$model_root/sparrow_6cam/model.sdf" "$model_root/sparrow_6cam_base/model.sdf" <<'PY_SPARROW_MASS'
from pathlib import Path
import math
import sys
import xml.etree.ElementTree as ET

model_path, base_path = map(Path, sys.argv[1:])
for path in (model_path, base_path):
    if not path.is_file():
        raise SystemExit(f"Missing Sparrow SDF: {path}")
model = ET.parse(model_path).getroot()
uris = [str(node.text or "").strip() for node in model.findall(".//include/uri")]
if uris != ["model://sparrow_6cam_base"]:
    raise SystemExit(f"Sparrow include contract changed: {uris}")
base = ET.parse(base_path).getroot()
masses = {
    link.attrib.get("name", ""): float(link.findtext("inertial/mass", "nan"))
    for link in base.findall(".//link")
}
expected = {
    "base_link": 2.235692307692308,
    "rotor_0": 0.016076923076923075,
    "rotor_1": 0.016076923076923075,
    "rotor_2": 0.016076923076923075,
    "rotor_3": 0.016076923076923075,
}
if set(masses) != set(expected):
    raise SystemExit(f"Sparrow link set changed: {sorted(masses)}")
for name, value in expected.items():
    if not math.isclose(masses[name], value, rel_tol=0.0, abs_tol=1.0e-12):
        raise SystemExit(f"Sparrow mass changed: {name}={masses[name]} expected={value}")
total = sum(masses.values())
if not math.isclose(total, 2.3, rel_tol=0.0, abs_tol=1.0e-12):
    raise SystemExit(f"Sparrow total dynamics mass changed: {total}")
mesh_root = base_path.parent / "meshes"
required_meshes = {
    "base_link.STL", "TC1.STL", "TC2.STL", "TC3.STL",
    "BC1.STL", "BC2.STL", "BC3.STL", "M1.STL", "M2.STL",
    "M3.STL", "M4.STL", "P.STL",
}
missing = sorted(name for name in required_meshes if not (mesh_root / name).is_file())
if missing:
    raise SystemExit(f"Sparrow meshes missing: {missing}")
print(
    "AURA_SPARROW_DYNAMICS_VALID: True "
    f"base_link_mass_kg={masses['base_link']:.15f} "
    f"simulated_total_mass_kg={total:.15f}"
)
PY_SPARROW_MASS

world="$PX4_DIR/Tools/simulation/gz/worlds/default.sdf"
if [[ ! -f "$world" ]]; then
  echo "PX4 default Gazebo world not found: $world" >&2
  exit 12
fi

echo "AURA_DEPENDENCIES_VALID: True"
