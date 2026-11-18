# Architecture

File này mô tả kiến trúc dự án

## Cấu trúc src/

```text
project/
│
├── simulator/
│   ├── environment.py
│   ├── map_generator.py
│   ├── robot.py
│   ├── sensors.py
│   └── simulator.py
│
├── slam/
│   ├── fastslam.py
│   ├── particle.py
│   ├── motion_model.py
│   ├── measurement_model.py
│   ├── landmark.py
│   ├── ekf.py
│   └── data_association.py
│
├── exploration/
│   ├── explorer.py
│   └── path_planning.py
│
├── visualization/
│   ├── renderer.py
│   ├── environment_view.py
│   ├── robot_view.py
│   └── slam_view.py
│
├── evaluation/
│   ├── localization.py
│   ├── mapping.py
│   └── metrics.py
│
├── config/
│   └── config.py
│
└── main.py
```

