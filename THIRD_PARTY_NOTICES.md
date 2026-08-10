# Third-Party Notices

This repository contains or interfaces with third-party software. The top-level
BSD 3-Clause License applies only to original project code and documentation.

## Point-LIO for Unitree LiDAR

- Path: `src/point_lio_unilidar`
- Upstream: <https://github.com/unitreerobotics/point_lio_unilidar>
- Based on Point-LIO: <https://github.com/hku-mars/Point-LIO>
- License: GNU General Public License v2.0, as provided in the component's
  `LICENSE` file. Nested IKFoM code retains its included license notice.

## Unitree LiDAR SDK and ROS Driver

- Paths: `src/unitree_lidar_sdk`, `src/unitree_lidar_ros`
- Upstream: <https://github.com/unitreerobotics/unilidar_sdk2>
- License: BSD 3-Clause in the upstream project. Copyright and attribution
  remain with Unitree Robotics and the upstream contributors.

## RKNN YOLOv5 Multithreading Helper

- Path: `src/animal_yolov5`
- Upstream reference: <https://github.com/leafqycc/rknn-cpp-Multithreading>
- License: Apache License 2.0, included at `src/animal_yolov5/LICENSE`
- Additional references:
  - <https://github.com/ultralytics/yolov5>
  - <https://github.com/rockchip-linux/rknn-toolkit2>
  - <https://github.com/airockchip/rknn_model_zoo>

Model files may be derived from project-specific training or upstream example
models. Users are responsible for confirming that their datasets, exported
weights, and deployment environment satisfy all applicable license terms.
