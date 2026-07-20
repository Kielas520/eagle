# 架构设计

三层架构：config / task / hardware

## 数据流

```
Kinect (pyk4a) ──► Camera.snapshot() ──► T_cam_marker
TRON2 (WS)     ──► Robot.fetch_tcp() ──► T_base_tcp
                         │
                    Collector (Rich UI)
                         │
                    Solver (Tsai-Lenz)
                         │
                    JSON 输出
```
