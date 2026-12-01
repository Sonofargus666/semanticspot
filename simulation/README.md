# Run the Webots experiments

The recorded session used Webots R2025a and ROS 2 Lyrical on Ubuntu. The packaged launcher loads the final RGB-D sensor configuration, both front cameras, odometry and the gait driver. The pose adapter and launcher were reconstructed for this checkout from the project interfaces and the R2025a Spot example.

The resolver and world-preparation tests pass offline. The packaged driver chain was also checked with simulated device interfaces and synthetic images. An end-to-end Webots run of the reconstructed launcher is still pending.

## Start the factory

Use a ROS 2 shell with `webots_ros2_driver`, `rclpy`, the geometry, navigation, sensor and standard message packages, and NumPy. The camera viewers and colour detector also use OpenCV. Install the Webots R2025a desktop application and point `WEBOTS_HOME` at its installation directory if it is outside `/usr/local/webots`.

Run the following from the root of this repository. The external checkout supplies the Bézier gait and leg inverse kinematics. If its `webots_spot` package is already on your Python path, you can use the installed copy.

```bash
source /opt/ros/lyrical/setup.bash
git clone https://github.com/MASKOR/webots_ros2_spot.git .deps/webots_ros2_spot
git -C .deps/webots_ros2_spot checkout 0edc3a1cbe9bb4a00dea24cfe7460e545caf0457
export PYTHONPATH="$PWD/simulation:$PWD/.deps/webots_ros2_spot${PYTHONPATH:+:$PYTHONPATH}"
export WEBOTS_HOME="${WEBOTS_HOME:-/usr/local/webots}"
python3 simulation/prepare_world.py "$WEBOTS_HOME/projects/robots/boston_dynamics/spot/worlds/spot.wbt"
ros2 launch "$PWD/simulation/semanticspot_launch.py"
```

The preparation step writes `build/semanticspot_rgbd.wbt`. It loads the standard factory from the Webots installation and adds the external controller and co-located RGB camera and range finder. Use the same ROS environment for the following commands. Start them from the repository root.

## Select a station

In one terminal, listen with `ros2 topic echo /spot/semantic_goal`. In another terminal, run the bridge and give it a destination.

```bash
python3 ros2/semanticspot_semantic_bridge.py
```

For the red-machine inspection station the message contains `"station_id": "inspection_a"` and `"calibrated": false`. Motion trials have their own entry points.

## Try a short movement

With the simulation playing and a clear area around Spot, send the standing pose and allow the transition to finish. Run one velocity controller at a time.

```bash
ros2 topic pub --once /spot/pose std_msgs/msg/String "{data: stand}"
python3 ros2/semanticspot_turn_15deg.py --degrees 15
python3 ros2/semanticspot_waypoint_25cm.py --meters 0.25
```

The controllers consume `/spot/odom` and publish `/cmd_vel`. Each trial uses the robot's pose at the beginning of that trial as its reference.

## Inspect detections

Open the viewers and the detector in separate terminals as needed.

```bash
python3 ros2/semanticspot_camera_viewer.py
python3 ros2/semanticspot_rgbd_viewer.py
python3 ros2/semanticspot_yellow_depth_detector.py
```

| Node | Input | Output |
| --- | --- | --- |
| Yellow detector | `/spot/rgbd/color/image_raw`, `/spot/rgbd/depth/image_raw`, `/spot/rgbd/color/camera_info` | `/spot/detections` with a colour candidate, depth and bearing when available |
| Landmark mapper | `/spot/detections`, `/spot/odom` | `/spot/semantic_landmarks` and a JSON file in `~/semanticspot_ws/semanticspot_sim/data/` |
| Optional YOLO-World detector | RGB-D images and colour camera intrinsics | `/spot/detections_ai` with tentative class labels |

Run the mapper with `python3 ros2/semanticspot_landmark_mapper.py`. The optional model-based detector requires Ultralytics with YOLO-World support and its model weights. Run `python3 ros2/semanticspot_ai_object_detector.py --help` in that environment for model and device options.

## Dependencies and credits

Cyberbotics supplies the Spot model, example factory and reference joint poses. The project reads the world from the local Webots installation. [Webots R2025a Spot assets](https://github.com/cyberbotics/webots/tree/R2025a/projects/robots/boston_dynamics/spot)

MASKOR supplies the gait and kinematics modules used by the walking controller. [Pinned upstream source](https://github.com/MASKOR/webots_ros2_spot/tree/0edc3a1cbe9bb4a00dea24cfe7460e545caf0457)
