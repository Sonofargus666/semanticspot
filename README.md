# SemanticSpot

SemanticSpot explores how a simulated Boston Dynamics Spot can interpret a destination and sense nearby landmarks in a factory. When two inspection stations match an English command, the Python resolver asks which one the user means. In Webots, ROS 2 nodes use odometry for short movements and a robot-mounted RGB-D camera to measure the position of a yellow object.

![Spot standing between a stack of barrels and a yellow rubber duck in the Webots factory](docs/screenshots/01-spot-in-the-factory.png)

## What Spot saw

The two screenshots show the same rubber duck at different positions relative to the camera. The detector selects a yellow region in the RGB image, measures its median optical-axis depth and calculates its bearing from the camera intrinsics. Positive bearing points to the right in the image.

| First observation | Second observation |
| --- | --- |
| ![RGB image with a box around the duck and its matching depth image](docs/screenshots/11-yellow-candidate-at-151cm.png) | ![The duck appears closer and farther right in the next RGB and depth images](docs/screenshots/12-yellow-candidate-at-116cm.png) |
| 1.51 m deep, 1.9° left of centre | 1.16 m deep, 8.8° right of centre |

The full gallery follows the factory layout, front cameras, RGB-D mount and measurements. [View all 14 original screenshots](docs/gallery.md).

## Try the station resolver

From the repository root, run the command-line demo with Python 3.10 or later. It uses only the standard library.

```bash
python3 main.py
```

Enter `Go to the inspection station`. The map contains two matches. Reply `near the red machine` to select **Inspection Station A**, or `near the blue cabinet` to select **Inspection Station B**. Enter `quit` to finish.

```bash
python3 -m unittest discover -s tests -v
```

## Simulation experiments

| Component | Behaviour |
| --- | --- |
| Language to ROS 2 | Publishes the resolved station ID on `/spot/semantic_goal`. The station map contains illustrative coordinates. |
| Motion and odometry | Interpolates sit, stand and lie poses. Short forward and turning trials use gait control with feedback from simulated GPS and the inertial unit. A 15° turn ended at 13.78° of rotation. A separate 25 cm waypoint trial ended 4.2 cm from its target. These are individual runs. |
| RGB-D perception | Publishes registered colour and depth images from a 320 × 240 sensor pair. HSV segmentation provides the detections pictured above. |
| Experimental extensions | A mapper combines detections with odometry using approximate camera extrinsics. A separate YOLO-World node can produce candidate object labels. The gallery documents the colour-based detector. |

The language bridge and motion controllers are separate experiments. Autonomous travel to a named station would require calibrated station poses and a path planner. All recorded motion and imagery come from Webots.

For the launcher, dependencies, ROS topics and individual commands, see the [simulation guide](simulation/README.md).
