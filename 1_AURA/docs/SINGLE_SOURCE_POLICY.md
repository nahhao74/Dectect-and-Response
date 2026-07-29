# AURA Single-Source Policy

Canonical source location:

```text
/home/nahhao74/px4_ros2_ws/Detect_and_Respond_Module/1_AURA
```

Rules:

- Only this source tree is maintained.
- Updates overwrite code in place.
- Do not create `AURA_vX`, `1_AURA_vX`, `final`, or `latest` folders.
- Do not create versioned ZIP names unless explicitly requested.
- Preserve `data/raw`, `data/current`, and `data/metadata` while updating code.
- The `1.0.0` value in ROS metadata is fixed because `package.xml` requires a valid version. It is not a release counter.
