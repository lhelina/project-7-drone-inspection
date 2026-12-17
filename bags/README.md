# Bags

Recorded flights (rosbag2, MCAP format, the Jazzy default). The bag files are
large, so git ignores everything in this folder except this README. Share them
through a drive link if someone needs them.

## Record

Let the evaluator record the flight it is scoring. The bag is named after the
run, for example `bags/20261217-183001_wind_baseline/`:

```bash
ros2 launch launch/baseline.launch.py world:=wind_turbine bag:=true
python3 scripts/run_evaluation.py live --world dev --label full --bag   # next to your own launch
python3 scripts/run_evaluation.py campaign --label baseline --bag      # every scenario
```

Recorded topics: `/clock /odom /imu /reference /mission_complete /tf /tf_static
/x500/command/motor_speed /camera/camera_info /wind/force /wind/velocity
/baseline/phase /inspection_status /tag_detections` (the last two only when
the inspection node publishes them). Add `--bag-images` to also record
`/camera/image_raw`. That adds about 9 MB per second of flight.

By hand, with any topics you like:

```bash
ros2 bag record -o bags/my_test --use-sim-time /odom /imu /reference /tf /tf_static
```

## Replay and inspect

```bash
ros2 bag info bags/<run_id>
ros2 bag play bags/<run_id> --clock      # then open Foxglove or rqt_plot
```

Foxglove can also open the `.mcap` file directly (File > Open local file).
