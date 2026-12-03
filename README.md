# Xunsheng 主动寻源项目

本目录是“面向室内遮挡间歇声源的无人车主动寻源研究”的唯一项目工作区。

## 当前入口

- `PROJECT_STATUS.md`：阶段状态与验收门。
- `虚拟机项目实施方案.md`：总体实施方案。
- `existing_map/`：已确认的先验占据栅格地图。
- `ros2_ws/`：ROS 2 Jazzy 工作区。
- `tools/validate_map.py`：地图资产校验工具。
- `scripts/verify_stage0.sh`：阶段0一键验收。

## 阶段0验收

```bash
cd /home/rufus-dargon/xunsheng
bash scripts/verify_stage0.sh
```

构建、安装、日志和后续实验产物都必须留在本项目目录内。
