# 阶段二：在线建图与间歇声源寻源闭环

## 目标与数据边界

本阶段把在线 SLAM、未知区域探索、间歇声源仿真、概率声学观测和声源接近逻辑连成一条仿真链路。`active_seeker` 仅订阅在线 `/map`、`map -> base_footprint` TF 和 `/acoustic/observation`。它不订阅 `/sound_source/truth`，不读取参考地图，也不使用既有可观测性图。

观测仿真器需要生成被墙体遮挡后的概率观测，因此 `observation_node` 内部读取 `propagation_map` 作为仿真环境真值。该文件只影响传感器输出，不传给 seeker、SLAM、Nav2 或前沿目标选择器。实验评估器才读取在线保存地图和参考地图进行比较。默认声源位置和活动模式由 `source_scenarios.yaml` 中的静态门口长静默场景提供。

## 决策方法

1. 没有稳定的目标位置估计时，使用 SLAM `/map` 提取未知区前沿，发送 Nav2 安全目标。
2. 每条满足强度与置信度门槛的声音方位，按其时间戳变换到地图坐标系并加入短时历史。
3. 当至少三条正向方位射线具有足够基线、夹角和一致的交会位置时，采用鲁棒两射线候选与多数内点筛选估计目标。
4. 若估计位置处于 SLAM 已知自由空间，则导航到估计点。估计尚未可靠时，近期一致方位会对前沿排序施加方向偏置。
5. “找到目标”暂定义为机器人进入估计点 0.9 米范围内，并在最近五次观测中有至少三次较强且与估计方位一致的声学峰。这个定义比单次最大强度稳健，也能适应间歇静默。后续实验可按目标距离和最终声学强度分布校准半径与确认窗口。

## 运行

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch xunsheng_mapping active_acoustic_search.launch.py \
  scenario:=static_door_development_long \
  max_simulation_seconds:=900 \
  map_output:=$PWD/results/stage8/active_search/online_map
```

可以通过 `scenario`、`activity_pattern`、`seed`、`x_pose`、`y_pose` 和 `yaw_pose` 更换可复现实验条件。`propagation_map` 仅供观测仿真器使用。

## 验证状态与已知限制

当前已完成构建和接口短联调，确认 SLAM、Nav2、source truth、acoustic observation 和 seeker 均能启动，探索器成功执行在线地图前沿目标。100 秒烟雾测试中 seeker 收到多条方位并得到约 `(0.23, 2.90)` 的晚期估计，但到时限仍未满足目标确认条件。按本场景初始位姿变换，声源理论局部坐标约为 `(1.32, 2.83)`，仍有约 1.1 m 误差，需要排查回波峰选择、里程计/SLAM 坐标对齐及噪声鲁棒性。这次实验不能算寻源成功。

阶段二结束时直接从最后一帧 `OccupancyGrid` 写入 PGM/YAML，避免在 shutdown 阶段另起 map saver 丢失 `/map` 消息。地图序列化已新增单元测试。测试覆盖方位交会、弱几何条件拒绝、过期观测剔除、近期方向估计和地图编码。

当前 tracker 使用单峰强度和置信度门槛，镜面反射峰可能形成错误交会。前沿探索、地图扩大和声源接近复用相同的 Nav2 在线地图，但该地图当前覆盖率仍有限。建议后续记录估计误差、声源真实距离（只由评估器读取）、寻找成功率、耗时、地图覆盖率和碰撞事件，分别验证感知与导航失效原因。

声学仿真仍是概率观测模型，不含波动方程、真实脉冲响应或混响多径。当前阶段只验证软件闭环与算法接口。
