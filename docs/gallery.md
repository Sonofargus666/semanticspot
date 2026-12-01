# SemanticSpot in Webots

These are captures from the 22 November 2026 simulation session in Webots R2025a. Open an image to inspect the full-resolution recording.

| Factory floor | Overhead view |
| --- | --- |
| ![Spot, barrels, cones and a yellow duck on the factory floor](screenshots/01-spot-in-the-factory.png) | ![Overhead factory scene showing the robot, duck, crates and pallets](screenshots/02-factory-overview.png) |

## Front cameras

| Camera overlays on the robot view | Duck in the camera preview |
| --- | --- |
| ![Webots front camera overlays next to Spot](screenshots/03-front-cameras.png) | ![Yellow duck visible in the front camera overlay](screenshots/04-duck-in-front-view.png) |
| ![Overhead inspection of the front camera views and duck position](screenshots/05-front-view-alignment.png) | ![Duck visible in both front camera views with the robot seen from above](screenshots/06-front-camera-framing.png) |

## RGB-D camera

| Initial RGB-D mount | Adjusted camera orientation |
| --- | --- |
| ![Initial robot-mounted RGB-D camera views in Webots](screenshots/07-rgbd-mount.png) | ![Forward-facing RGB-D views after adjusting the simulated sensor mount](screenshots/08-rgbd-orientation.png) |

| RGB and depth viewer | Duck in both channels |
| --- | --- |
| ![Robot camera image beside the colour-mapped depth image](screenshots/09-rgb-and-depth.png) | ![Yellow duck visible in the RGB channel and its outline present in the depth channel](screenshots/10-duck-in-rgbd.png) |

## Yellow-object measurements

| 1.51 m at −1.9° | 1.16 m at +8.8° |
| --- | --- |
| ![Detector bounding box, centroid and depth for the first observation](screenshots/11-yellow-candidate-at-151cm.png) | ![Detector bounding box, centroid and depth for the second observation](screenshots/12-yellow-candidate-at-116cm.png) |

Depth refers to distance along the optical axis. Bearing is measured from the camera centreline.

## World coordinates

| Rubber duck | Spot |
| --- | --- |
| ![Webots scene inspector with the rubber duck selected and its world pose visible](screenshots/13-duck-world-pose.png) | ![Webots scene inspector showing the Spot model's position and rotation](screenshots/14-spot-world-pose.png) |

The last pair shows the simulator's world coordinates. The detector measurements above come from the simulated camera.
