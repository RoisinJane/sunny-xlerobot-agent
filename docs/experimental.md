# Experimental components

These modules are included for development, not advertised as completed physical capabilities:

| Modules | Role | Prerequisites |
|---|---|---|
| kinematics.py | Measured five-axis POE FK/IK | Actual axes, reference raw values, TCP and independent measurements |
| handeye.py, calibrate.py | Offline target pose / eye-to-hand solve | Calibrated images, synchronized poses, held-out validation |
| task_node.py, autonomy.py | Trajectory / grasp / navigation actions | Commissioned profiles, coherent frames, physical path review |
| perception.py | Object detection plus aligned depth | Local YOLO weights, ultralytics, RGB/depth/intrinsics and extrinsics |
| nav_config.py, navigation.launch.py | Nav2 adapter | Nav2, map/localization, verified odometry, footprint and observations |
| delivery.py | Local task orchestration | Individually validated stages and appropriate tray placement |

`autonomy.yaml` defaults to uncommissioned and has no taught recipes. `configuration_drafts/` contains deliberately incomplete measurement worksheets. Do not replace missing measurements with example dimensions.

`install_autonomy_dependencies.sh` installs optional ROS packages only; it no longer edits APT sources. Install a Gemini 335-compatible Orbbec driver using its upstream instructions, then explicitly pass your camera serial to `run_gemini_depth.sh`. The distribution package is not assumed to support every SDK/device version. Do not capture the same camera through both SDK and V4L2.

Primary actions: ArmTrajectory, Grasp, Navigate, FetchDeliver. Native encoder radians are not URDF zero-referenced angles. Trajectory validation does not implement full-body collision avoidance. Depth slices are not full obstacle coverage. A task pipeline is not a learned grasp policy.

ACT integration, demonstration collection, training and inference are future work. No trained policy or success-rate claim is shipped.
