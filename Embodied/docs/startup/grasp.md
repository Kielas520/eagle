# 抓取启动

## VLM 抓取（LocateAnything）

```bash
conda activate locateanything
cd ~/eagle/Embodied

# 预览（dry-run，不动机器人）
bash scripts/grasp.sh --backend vlm --text "盒子"

# 连续抓取 + 朝向估计
bash scripts/grasp.sh --backend vlm --loop --text 盒子 --use-close-box-yaw

# 真机（⚠️ 确认急停可达）
bash scripts/grasp.sh --backend vlm --loop --text 盒子 --use-close-box-yaw --yes
```

## YOLO 抓取

```bash
bash scripts/grasp.sh --backend yolo --classes mouse
bash scripts/grasp.sh --backend yolo --loop --yes
```

## 流程

```
home(双臂) → 开爪 → 视觉检测 → MoveP 逼近 → 闭爪 → via(右) → drop(右) → via(右) → home(右)
```

左手 home 后全程锁定。

## 配置

- 抓取参数：`config/grasp_params.json`
- Home/Drop/Via 关节：`config/home.json`
- 环境变量：source `config/env.sh`
