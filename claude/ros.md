# ROS link in full: rosbridge, launch, topic contracts

Moved out of `CLAUDE.md` (2026-11-30). `CLAUDE.md` keeps a short version of both sections.

## How it fits together

```
 RoverFlake2 nodes  <-- DDS (any RMW / domain) -->  rosbridge_websocket  <-- WebSocket JSON :9090 -->  Unity (rover_sim)
```

- **ROS connection = rosbridge.** `ros-jazzy-rosbridge-suite` (apt) is the only ROS-side dependency, and nothing gets built.
  The Unity side is our own small client in `rover_sim/Assets/Scripts/Ros/` with no packages or native plugins.
  Unity starts rosbridge automatically when you press Play (if nothing is already on port 9090) and stops it afterwards.
  It also starts `rosbridge_streams` on 9091 for the cameras (else fast `/cmd_vel` starves): see `claude/rosbridge-camera-starvation.md`.
  If Unity was started from a terminal with ROS sourced, rosbridge gets that terminal's environment.
  Otherwise it goes through `bash -i`, i.e. `~/.bashrc`, so `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` match your terminals.
  Either way, if `rover_msgs` isn't on the path yet, the RoverFlake2 workspace's `install/setup.bash` is sourced too (path: Esc >
  ROS > ROVERFLAKE2 WORKSPACE, default `~/RoverFlake2` or `$ROVERFLAKE2_WS`). All of that is `Ros/RosProcess.cs`, shared by
  rosbridge and the nodes started from the menu (`Ros/RosNodeRunner.cs`, stopped when Play stops; players: `--ros-run "<cmd>"`).
- **Why not Ros2ForUnity / ROS-TCP-Connector?** Ros2ForUnity (used before) ships native binaries built per distro.
  It only supports Humble and refuses to run on Jazzy; that was the reason the sim broke. ROS-TCP-Endpoint isn't
  packaged for Jazzy and needs building. rosbridge is maintained, packaged for Jazzy, and doesn't care which RMW or
  domain you use.
- **Multiplayer clients have no ROS** (`RosConnection.SetOffline`): only the host talks to ROS; publishers on a client drop
  everything and rosbridge is never launched there. The host publishes each joined player's astronaut suit camera as
  `/astronaut2/camera/...`, `/astronaut3/...` (rendered only while subscribed). See `claude/multiplayer.md`.
- **Bandwidth limits of rosbridge** (measured on a dev laptop, raw `sensor_msgs/Image`): 640x480 @ 30 Hz fine,
  1280x720 about 15 Hz, 1920x1080 about 6 Hz. So raw cameras default to 640x480, and high-res feeds use
  `CompressedCameraCapture` (JPEG, encoded off the main thread). Each camera stream gets its own WebSocket so images
  never delay small messages. If we ever need much more bandwidth (e.g. several RGBD streams), that is when to look
  at a native transport again. Keep the `Ros.Advertise/Subscribe` API so scripts don't care.
- **Unity 2022.3.62f3 LTS**, built-in render pipeline (no URP/HDRP). Unity 6 would also work; we just haven't needed it.
  If you upgrade, change `ProjectSettings/ProjectVersion.txt` through the editor and re-run the checks below.


## Topics (what RoverFlake2 sees)

| Topic | Type | Script |
|---|---|---|
| `/left_wheel_speeds`, `/right_wheel_speeds` (sub) | std_msgs/Float64MultiArray | `MotorController`, DRIVE INPUT = ROVERFLAKE2 (default): stands in for RoverFlake2's `motor_control_node`. data[0] = m/s at the wheel in motor direction (left motors mirrored: `wheel_speed_node` sends -linear + angular), < 0.05 = stop, clamp 3.5, ramp 50 rad/s². Keeps the last speed like the real node (no timeout). `/cmd_vel` then needs `wheel_speed_node` (Esc > ROS) |
| `/drive/feedback` | rover_msgs/DriveFeedback | `MotorController` (ROVERFLAKE2 mode), 1 Hz, motors 0-2 right, 3-5 left, motor direction, m/s and rad |
| `/cmd_vel` (sub) | geometry_msgs/Twist | `MotorController`, DRIVE INPUT = /CMD_VEL DIRECT (bypass, `--drive-input cmdvel`): skid-steer, real m/s and rad/s with `turnSlipFactor`. Wheels stop 0.5 s after the last command, so publish continuously. Arrow keys and benches call this path directly in either mode |
| `/odom` | nav_msgs/Odometry | `MotorController`: wheel odometry, `odom` -> `base_link` |
| `/wheel_joint_states` | sensor_msgs/JointState | `MotorController`: position, velocity, effort = wheel torque (N·m) |
| `/imu/data` | sensor_msgs/Imu | `ImuSensor` (on `chassis_link`) |
| `/gps/fix` | sensor_msgs/NavSatFix | `LocationStuff` (`GPS` child of `chassis_link`): origin 49, -123 (per-scene override); 1 Unity unit = 1 m; +z north |
| `/scan` | sensor_msgs/LaserScan | `HorizontalLidarScanner`: 10 Hz, CCW, +inf = no hit |
| `/camera/image_raw`, `/camera/camera_info` | Image, CameraInfo | `RGBCameraCapture` |
| `/camera/image/compressed` | CompressedImage | `CompressedCameraCapture` |
| `/arm/command` (sub) | rover_msgs/ArmCommand | `ArmController`: same topic/contract as the real arm driver (`arm_commands.h`): 'V' jog deg/s, 'P' position in output revs, 'S', 'Z', 'H', 'G'. NaN = leave that axis alone, index 6 = end effector. No sim_helper needed. Axes are steppers (see Arm) |
| `/arm/sim_command`, `/arm/ee_command/sim` (sub) | Float64MultiArray, Float64 | `ArmController`: legacy sim_helper topics, ignored while `/arm/command` is active |
| `/joint_states`, `/arm/sim_feedback` | JointState, Float64MultiArray | `ArmController` |
| `/astronaut/camera/image_raw`, `/astronaut/camera/camera_info` | Image, CameraInfo | `RGBCameraCapture` on the astronaut's suit camera (640x480 @ 15 Hz, frame `astronaut_camera_link`; a second astronaut gets `/astronaut2/...`) |
| `/chatter` / `/listener` | std_msgs/String | `testnode` (connection test, SampleScene) |
