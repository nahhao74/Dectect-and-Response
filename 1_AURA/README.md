# AURA — Adaptive UAV Wind Recognition and Attenuation

ROS 2 package: `aura_data_acquisition`

AURA owns its PX4/Gazebo stack scripts, scenario contract, and vehicle collector; no legacy dataset package is required at runtime.

Canonical project root:

```text
/home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA
```

## Source policy

AURA now uses one source tree only. Future code changes overwrite this folder. No versioned source folders or versioned archives are created unless explicitly requested. Raw and processed data are preserved during code updates.

The `1.0.0` value in `package.xml` is fixed technical ROS metadata, not a release counter.

## Scope

- Sparrow 6CAM in PX4/Gazebo.
- Two UAVs A/B collected in parallel.
- Horizontal wind only.
- Operating labels: `HOVER` and `MOVING`.
- No vibration scenarios, labels, or spectral vibration features.
- Automatic performance mode and CPU affinity allocation.
- Online quality monitoring with fail-closed aborts.
- Bounded process logs and disk-space guards.
- Automatic streaming merge, split, manifest, and validation.

## Put the code at the canonical path

Extract the supplied `1_AURA.zip` into:

```bash
mkdir -p /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module
cd /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module
unzip -o ~/Downloads/1_AURA.zip
```

For later updates, use the same command with `unzip -o`; existing files are overwritten and data files are not deleted. The included `install_or_update.sh` can also synchronize a temporary extracted copy into the canonical location while preserving all data directories.

## Build

```bash
cd /home/nahhao74/px4_ros2_ws
source /opt/ros/jazzy/setup.bash
source .venv-varx-gru/bin/activate

rm -rf build/aura_data_acquisition install/aura_data_acquisition
colcon build --symlink-install --packages-select aura_data_acquisition
source install/setup.bash
```

Because `colcon` recursively discovers packages, the package can remain under `Detect_and_Respond_Module/1_AURA`; it does not need to be inside `src/`.

## Self-check and preflight

```bash
ros2 run aura_data_acquisition aura_self_check \
  --root /home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA

ros2 run aura_data_acquisition aura_preflight --profile smoke
```

Expected:

```text
AURA_SELF_CHECK_PASS
AURA_PREFLIGHT_PASS
```

## Smoke collection

```bash
ros2 run aura_data_acquisition aura_collect \
  --profile smoke \
  --campaign-id aura_smoke_01
```

## Full collection

```bash
ros2 run aura_data_acquisition aura_collect \
  --profile full \
  --campaign-id aura_full_01
```

Resume:

```bash
ros2 run aura_data_acquisition aura_collect \
  --profile full \
  --campaign-id aura_full_01 \
  --resume
```

## Rebuild an existing campaign without rerunning Gazebo

```bash
ros2 run aura_data_acquisition aura_rebuild \
  --campaign-id aura_smoke_01 \
  --profile smoke
```

You may also provide an absolute legacy campaign path:

```bash
ros2 run aura_data_acquisition aura_rebuild \
  --campaign-root /absolute/path/to/existing/raw/campaign \
  --profile smoke
```

## Data layout

```text
1_AURA/
├── data/
│   ├── raw/       # immutable source campaigns
│   ├── current/   # overwritten rebuild output
│   └── metadata/
├── config/
├── scenarios/
├── aura_data_acquisition/
├── scripts/
├── tests/
└── docs/
```

Detailed acquisition requirements are in `docs/01_AURA_Data_Acquisition.md`.
