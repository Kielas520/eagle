# 系统架构

## 三层设计

```
main_grasp.py / main_detect.py / main_viz.py     ← 薄入口（CLI + 组装）
        │
   src/                                           ← 任务层
   ├── grasp/    抓取管线
   └── detect/   实时检测
        │
   src/vision/                                    ← 视觉层
   ├── vlm.py    LocateAnything Worker + Client
   ├── yolo.py   YOLO + ByteTrack
   ├── tracking.py  OSTrack + Kalman
   └── yaw_estimate.py  朝向估计
        │
   src/hardware/                                  ← 硬件层
   ├── camera.py  Azure Kinect + 深度投影
   ├── robot.py   TRON2 WebSocket + TF
   └── interface.py  Protocol 抽象
        │
   lib/                                           ← 底层库（同样按模块）
   ├── camera/   kinect / depth / pose3d
   ├── robot/    tf / ros_pub
   ├── vision/   vlm / yolo / ostrack / kalman / ...
   └── grasp/    approach / executor / params / targets
```

## 数据流

```
Azure Kinect (pyk4a)  ──► VLM / YOLO ──► bbox + depth → cam XYZ
                                              │
                                    手眼标定 JSON
                                              │
                                     base_Link XYZ
                                              │
                              ┌── 抓取管线 ──┐
                              │   approach   │
                              │   executor   │
                              │   targets    │
                              └──────────────┘
                                              │
                              TRON2 WebSocket (MoveJ/MoveP/Claw)
```

## 关键依赖

| 层 | 外部依赖 | 内部依赖 |
|----|---------|---------|
| hardware | pyk4a, websocket-client, rclpy(可选) | — |
| vision | transformers, ultralytics, OSTrack | hardware |
| grasp/detect | opencv-python, rich | hardware + vision |
