# Xunsheng 主动寻源项目

本目录是“面向室内遮挡间歇声源的无人车主动寻源研究”的唯一项目工作区。

## 当前入口

- `PROJECT_STATUS.md`：阶段状态与验收门。
- `虚拟机项目实施方案.md`：总体实施方案。
- `existing_map/`：已确认的先验占据栅格地图。
- `ros2_ws/`：ROS 2 Jazzy 工作区。
- `tools/validate_map.py`：地图资产校验工具。
- `scripts/verify_stage0.sh`：地图、构建和接口验收。
- `scripts/test_workspace.sh`：构建后运行项目和 ROS 包的全部单元测试，自动加载本地接口并隔离不兼容的 pytest 插件。
- `ENVIRONMENT.md`：从干净系统重建开发环境。

## 本地实验监控

[打开监控面板](http://127.0.0.1:8765/) 可分别查看工程联调与正式实验。服务只绑定虚拟机的回环地址。
在远程 VS Code 中，可通过「端口」面板将虚拟机 8765 端口转发到本机。使用 Python 3、
Pillow、PyYAML 和 psutil，浏览器无需联网或安装前端依赖。

当前用户级服务名为 `xunsheng-monitor`。如需在会话重启后单独启动面板，在主工作区执行
`python3 -m tools.monitor`，需要更换端口时加 `--port 8766`。面板只读现有数据，
关闭它不会停止实验。保留 `results/stage7/batches/` 中的联调批次 `release-check-01` 和原批次 `formal-01`，
以及[恢复批次](results/stage7/watch-formal-01.2oswYi/formal-01-resumed-124-155/continuation.json)和它们引用的两个工作树。
启动时核对原清单和摘要校验值、版本、任务输入及已评分行。恢复批次完整且匹配时，概览和逐窗回放均使用恢复记录，否则使用原批次。页面副标题标识所选批次。底图从联调工作树读取。
“全批重放通过”要求重放表逐条匹配评分尝试和终态，且完整性、同步、停机及重放一致性均通过。面板不会启动新重放。

- 页面可见时每 10 秒更新，默认跟随正式批次。点击记录的「查看」或拖动时间轴可固定回放，
  点击「跟随当前」恢复。曲线为机器人定位轨迹，橙色为每窗相对位置概率，未叠加声源真值。
- 完成数含已评分的超时和算法失败，确认率和超时率均以已评分条数为分母。
  「需检查」包括运行故障、记录不完整、重放不一致、误停、接触和急停等情况。
  活动试次超过 5 分钟无日志更新会提示检查，不会自动重跑。
- 「策略表现」可切换核心组、移动组和消融组，只统计各策略均已评分且任务输入相同的完整配对块。
  消融组引用同批核心组的主动策略。分组选择只影响这张表，概览仍统计全批。
- 回放显示当前窗的停听资格、声学证据、视点数、区域和机器人附近后验，以及连续确认窗数。
  超时提示依据整条试次的统计，多个条件可能同时未满足。
- 预计剩余时间在当前批次至少 3 条已评分后显示，以单次实际总耗时中位数乘以未完成条数，
  包括正在执行的试次。策略与场景的先后顺序会影响估算。各耗时分别取中位数，
  启动及清理已包含构建和制图。CPU 和内存为整台虚拟机的采样值。

## 阶段0验收

```bash
cd /home/rufus-dargon/xunsheng
bash scripts/verify_stage0.sh
```

构建、安装、日志和后续实验产物都必须留在本项目目录内。

地图校验与声学、规划运行时共用读取器。项目支持未旋转的 trinary 地图，
要求 negate 为 0、分辨率为有限正数、像素为最大灰度 255 的二进制 P5。
读取器只消费最大灰度后的一个分隔字节，首像素即使是空格或换行也会保留。

## 阶段8A在线声学测距建图（先于目标寻源）

当前先独立开发和验收建图。此模式不启动声源真值节点、目标声音观测器或寻源策略，不读取 `existing_map/`。小车使用轮式里程计、Gazebo 主动回波扫描、`slam_toolbox` 在线建图和未知区域前沿探索。隐藏参考地图只由离线评测器读取。

```bash
cd /home/rufus-dargon/xunsheng
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
xvfb-run -a -s "-screen 0 1280x1024x24" \
  ros2 launch xunsheng_mapping online_acoustic_mapping.launch.py \
  x_pose:=7.15 y_pose:=5.50 yaw_pose:=1.5708 \
  max_simulation_seconds:=900 \
  map_output:=$PWD/results/stage8/acoustic_mapping/online_map
```

Gazebo scan 插件需要 X server，因此无桌面执行时通过 `xvfb-run` 提供虚拟显示。扫描从 `/acoustic_echo_scan` 输入 slam_toolbox 和 Nav2。在线产物默认含 `online_map.yaml`、`online_map.pgm` 和 `online_map.run.json`。完成后用实验启动时相同的初始位姿做离线对齐：

```bash
PYTHONPATH=ros2_ws/src/xunsheng_mapping \
python3 -m xunsheng_mapping.compare_maps \
  existing_map/apartment_v9_furnished_map.yaml \
  results/stage8/acoustic_mapping/online_map.yaml \
  --initial-pose 7.15 5.50 1.5708 \
  --output results/stage8/acoustic_mapping/map_comparison.json
```

先运行静态验收：

```bash
bash scripts/verify_online_mapping.sh
```

**仿真边界**：当前主动回波是 Gazebo 几何首回波测距抽象，720 个方向、12 m 量程并加测距噪声。它没有真实声压波、频率吸收、房间脉冲响应和混响多径。方法调研及边界见 `ros2_ws/src/xunsheng_mapping/docs/method_references.md`。后续目标声音监听和寻源会等建图单独验收后再接入。

首轮建图联调的离线评分为参考已知区域覆盖率 47.7%、occupied IoU 0.273。复核发现前沿目标坐标曾错误翻转 `OccupancyGrid` 的行方向，现已修正并增加回归测试。修复后的第二轮 180 秒实验覆盖率为 56.0%，occupied IoU 为 0.339，free IoU 为 0.867。建图仍未达到高相似度目标，后续要重点解决家具和门口附近的导航停滞、前沿候选可达性以及覆盖范围不足。实验地图和指标留存在本地 `results/stage8/mapping-smoke4/`，该目录按项目规则不提交到 Git。

### 阶段8B间歇声源闭环

在线未知地图探索与声源接近闭环的阶段性实现、判据和限制见 [`active_search_stage2.md`](ros2_ws/src/xunsheng_mapping/docs/active_search_stage2.md)。启动方式如下：

```bash
bash scripts/run_active_search.sh gui \
  scenario:=static_door_development_long max_simulation_seconds:=900
```

这个 `gui` 模式会直接启动 Gazebo 图形界面，终端中同时显示 ROS 2、SLAM、Nav2、声学观测和寻源日志。也可以省略 `gui`，脚本在有 `DISPLAY` 时默认显示 GUI。无桌面或批量实验使用 `bash scripts/run_active_search.sh headless ...`，该模式使用 `xvfb-run`。底层 launch 参数也支持 `headless:=false`。

寻源节点使用在线 `/map`、地图 TF 和 `/acoustic/observation`。概率观测仿真器内部读取 `propagation_map` 模拟墙体遮挡，该地图不传给小车控制节点。一次 900 秒上限同配置运行揭示旧判据误报，估计误差约 2.78 m。加入主峰优先和独立侧视点复核后，一个同种子试次在 130.5 仿真秒确认找到目标，误差约 0.247 m。该次地图离线评分为覆盖率 56.48%、occupied IoU 0.308、free IoU 0.857。半米侧移定向复验未找到目标，在 218 仿真秒记录超时。摘要写入 `online_map.run.json`。

## 阶段6门口静止源先导

```bash
cd /home/rufus-dargon/xunsheng
bash scripts/run_door_trial.sh
```

可加 `long-silence` 验证静默后确认，`timeout` 验证导航取消，
或加 `grid` 用两个开发观察点验证地图信念网格。
声源时序与声学窗口共用仿真起点，报告检查起始偏移和窗口编号是否连续。
每次运行会输出一个独立的 `results/stage6/door.*` 目录，包含实际配置、
控制器事件、独立真值日志和 `summary.json`。首次评分会创建摘要。
再次评分保留原摘要，将复算结果打印到标准输出。

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval python3 -m xunsheng_eval.trial_evaluator score <试次目录>
```

先导试次沿预设观察点运行，验证 Nav2、信念、确认、停止和评分接口。
`active_search.launch.py` 使用地图信念网格，并根据 Nav2 路径长度和
地图估算净空评估导航候选。阶段 5 的路径评分回归可通过
`bash scripts/verify_stage5.sh` 运行。

## 阶段6批量联调

阶段6矩阵固定在
`ros2_ws/src/xunsheng_eval/config/stage6_matrix.yaml`，当前包含正常、长静默、
超时取消和密集信念网格四类工程场景，每类使用两个配对种子，共8次。先预演，
确认矩阵展开和磁盘门槛无误：

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.batch_runner plan \
  --batch-id stage6-check
```

执行及断点续跑：

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.batch_runner run \
  --batch-id stage6-pilot-01

PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.batch_runner resume \
  --batch-id stage6-pilot-01
```

批处理严格串行，成功试次不会重复执行，只有 `INFRASTRUCTURE_ERROR` 会在配置
上限内重试。任务失败会保留为结果，避免选择性重跑污染统计。每批输出：

- `manifest.json`：矩阵 SHA-256、Git 提交与脏状态、运行环境和完整试次表；
- `trials/<试次>/result.json`：全部尝试、返回码、原因和原始评分摘要；
- `summary.json`、`summary.csv`：按矩阵顺序汇总的机器可读结果。

运行器在同一项目目录内对批次加排他锁。每次启动前核对矩阵、Git 提交及源码、
运行配置、地图和运行脚本的 SHA-256。输入变更后使用新批次名。恢复时保留每个
尝试目录和日志。已记录任务终态但缺摘要时，从配置和原始日志复算。若无法验证
终态，保留为 `RUNNER_ERROR` 待查，避免重复执行已有结论的任务。

恢复跨场景试次时，运行器核对矩阵、已保存配置、终态与原始日志。若终态已写入
而摘要缺失或写入中断，复算分数会写入 `result.json` 的对应尝试，原始尝试目录
保持不变。`xunsheng_eval.rescore` 可读取这份带恢复标记的分数并再次复核。
复制批次时须保留清单、试次目录、实际配置和日志。配对统计会拒绝同一任务内
重复的策略记录，以及种子、场景、起点或时限不相符的记录。

管理进程意外退出时，已启动的试次脚本在独立会话内持有项目锁，可以继续执行
并清理资源，后续试次须等恢复批次才会启动。先查看当前尝试目录和日志，等锁
释放后使用原批次名和原矩阵执行 `resume`。手动按 Ctrl+C 会请求停止当前试次，
管理进程等待脚本清理。若同时强制终止整个环境，仍须检查原始记录是否完整。

阶段6静态验收入口：

```bash
bash scripts/verify_stage6.sh
```

这套8次矩阵是工程联调，不替代阶段7冻结后的160次正式实验。

2026-12-14动态矩阵结果为7/8通过。唯一失败试次中机器人已经进入真值附近，
但后验MAP区域仍在约2.37 m外，因此“双条件”没有确认；该结果作为算法失败保留，
不通过重跑或读取真值改写。评分摘要会输出 `truth_near_but_unconfirmed`、
`max_confirmation_streak` 和 `confirmation_gate_rejections` 辅助定位此类问题。

### 跨场景工程联调

启用路径检查时，主动策略和被动方位策略从占据地图生成候选观察点，固定路线仍用
预注册点。开发版有 220 个基础候选点，冻结版有 222 个。每轮最多向 Nav2 查询 8 条路径。主动策略用
区域概率和 4 秒短窗的稳定声学方位筛选候选点，优先访问近期未停听且能从另一侧观察
目标的区域。所有策略按 Nav2 的 0.20 m/s 线速度和 0.60 rad/s 转向速度估时，
计入初始转向和 1 秒到站开销。先用直线距离初筛，再按 Nav2 路长复核剩余时间。
主动策略和两项消融在选点时扣除相应的时间成本，预留 4.5 秒到站停听。
固定路线预留 2 秒停听，时间不足时原地听音，保留下一站。

被动策略跟随当前最强峰。静止源步长约 1.5 m，到点停听 2 秒，单独旋转仍按
0.50 rad/s 估时。移动源步长约 0.85 m，由 Nav2 完成转向，预留 4.5 秒到站停听。

启用证据时限的主动策略只从已完成的 LISTEN 或 WAIT 区间提取互补方位，按采样时间匹配观测、
信念和地图坐标系航向。每个样本须通过静止和检出检查，证据至少 0.60，最大后验
位置周围 0.8 m 内的概率至少 0.65。最近 4 秒内至少有两个方向一致的合格样本
才使用圆均值。停听结束时刻的样本不计入该次停听。

静止源在静默时可沿用以最新合格峰为终点的 4 秒短窗方位，证据年龄从原采样时刻算起。
运动会清空历史。证据年龄、预计行程及 3 秒采样预算合计不得超过 20 秒。
未得到稳定方位时，停听位置的净空低于 0.25 m 会按缺口比例扣分，权重沿用路径风险权重。
得到稳定方位且起点净空足够时，在后验峰另一侧的 0.55 m 圆弧上试选最多 5 个点，
与基础候选点共用 8 次查询。临时点须通过 Nav2 实测路径的全部互补条件才能入选。

移动主动策略优先考虑能及时提供互补方位的路线。最近合格样本的年龄、预计行程和
3 秒停稳采样预算之和须在 12 秒内。按距离目标点还差 0.15 m 即停下估算，
从该处看向后验网格，统计距离不超过 0.8 m 且与原方位相差至少 90° 的概率质量。
该质量达到 0.35、预计路径净空至少 0.25 m 时，优先前往并停听 4.5 秒。
开发版普通探索先听 3.0 秒（冻结版 3.5 秒）。缺少可及时配对的安全路线且稳定方位已有至少 1 秒时，
同一站最多额外补听一次 2 秒。移动主动策略到站后立即申请停听，路径查询仍逐个
发送，结果轮询间隔缩至 10 ms。这些工程参数只影响行动选择，确认规则保持独立。

开发版移动源滤波仅在网格启用、位置条件开启、停稳且检出强峰时，用开发集直视记录的距离与平均质量曲线补充方位信息。
取观测质量与最高置信峰置信度的均值，两者有分歧时放宽似然宽度。将位置边缘概率取 0.85 次幂后归一化，
保留各格内的条件活动分布，再加入恢复项并用方向和质量更新。当前仿真中直达峰置信度与质量同源，
该方法依赖仿真校准。实车使用前需要独立标定。移除 `moving_fix` 配置可以关闭这一步。
移动主动选点在候选排序和实测路径评分时每秒额外扣 0.025，实测路径回访扣 0.10，允许目标返回已访问区域。
静止策略、路径净空检查与评测端确认规则沿用原版。

[开发实验记录](results/stage6/iterate-1222/report.md)包含 Gazebo 对照、移动滤波重放和快速测试的适用范围。
[后续配对复验](results/stage6/iterate-1223/report.md)比较第二版与两个可选的移动源改动。默认仍用第二版。
在开发配置中，`viewpoints.moving.full_listen_after_short_trip` 为真时，若所选路径的预计行程
加 3 秒采样预算不超过 12 秒，普通搜索到站也听 4.5 秒。该判断只选停听时长，不授予互补视点优先权。
`moving_fix.limit_inward_bias` 为真时，强峰更新后，将标定质量高于峰置信度的网格总概率
限制在 0.5 以内。其余网格原有质量须超过 0.00001，区内比例与各格内活动条件概率保持不变。
两项均默认关闭。联合开启在同源噪声测试中退步，且仍有误停。

[长静默换站实验](results/stage6/iterate-1224/report.md)仅作为开发工具实验，提前结束等待后正前方换站可增加配对窗，但长静默仍有 95/96 超时，默认关闭。`wake_sharp` 在 320 条短静默测试中比默认多 2 次成功和 4 次误停，保留原位置概率指数 0.85。

[静默期转向复验](results/stage6/iterate-1224b/report.md)在另一组 96 条长静默快速轨迹中，默认成功 0 次，提前换站成功 1 次，转向后换站成功 3 次。短静默各 192 条，三版均成功 83 次、误停 7 次。该轮转向使用开发工具中的 `wake_turn`，未接入 ROS。运行 `bash results/stage6/iterate-1224b/validate.sh` 可复核本地归档，添加 `--rerun` 可重新生成快速轨迹。

[12 月 25 日复验](results/stage6/iterate-1225/report.md)已将可观测性地图遮挡查询改为批量计算。174,020 条射线与原算法一致，未缓存观察点的统计耗时中位数从 20.60 ms 降至 2.28 ms。及时转向和按观测波动调整误差的 `wake_spread` 仅用于开发模拟，压力测试有误停。运行 `bash results/stage6/iterate-1225/verify.sh` 可核对本机结果。

[移动声源距离修正](results/stage6/iterate-1225b/report.md)在开发工具中增加两个可选版本。`wake_range` 对可靠强峰混入当前窗的位置估计，`wake_range_stop` 仅在静默结束后向前换站的停听点启用。第一组短静默对照中，全程修正让误停从 4 次降到 1 次，成功也从 91 次降到 73 次。按换站启用保留了原版全部 192 条短静默结果。两版均未切换为 ROS 默认策略。

同一报告的[逐窗支持审计](results/stage6/iterate-1225b/support-audit.csv)显示，长静默的主要瓶颈是估计中心离机器人超过确认半径，以及缺少第二个有效支持视点。降低正式方位门或增加大幅前进没有通过开发筛选，确认规则和 ROS 默认策略保持不变。

在本机项目根目录运行 `bash results/stage6/iterate-1225b/verify.sh` 可复核配对统计和固定轨迹，附加 `--rerun` 可重跑快速模拟。单独对比历史移动声源开发记录时，使用 `python3 -m tools.replay_moving_filter --compare-range <attempt目录>`。该选项保留原有两种估计器，并增加 `wake_spread` 和 `wake_range`。历史记录无法反映改变选点后的实际运动。

[到站停听复验](results/stage6/iterate-1223b/report.md)在 448 组相同输入上比较三种移动源策略。
第二版成功 161 次、误停 13 次，两种自适应版本各成功 182 次、误停 19 次。默认保持第二版。
在 `viewpoints.moving` 下，`adaptive_listen_cap_s` 默认 0 秒，实验取 6 秒。
选择路线后，将 12 秒证据时限减去预计行程作为可用停听时间。
若 `adaptive_listen_respects_evidence_age` 为真，再减去最近合格方位样本的年龄，
没有样本时不延长。这个开关默认关闭。自适应只延长原本的 3 或 4.5 秒，到站再受任务剩余时间限制。
它不改变视点优先权或评测规则。

以下命令从项目根目录运行，只读取既有开发地图和日志。快速测试只接受移动门口、拐角开发轨迹，
使用直线路径和估计行程，无法验证实际控制、定位漂移或碰撞。

```bash
export PYTHONPATH="$(printf '%s:' ros2_ws/src/xunsheng_*)${PYTHONPATH:-}"
map_file=(results/stage7/batches/dev-1222-before/trials/*/attempt-01/observability_map.json)
python3 -m tools.dev_moving_loop "${map_file[0]}" --variants baseline combined --seeds {741281..741288}
python3 -m tools.dev_moving_loop "${map_file[0]}" --variants combined adaptive fresh --seeds 750000
python3 -m tools.dev_moving_loop "${map_file[0]}" --patterns short --seeds {743071..743080} \
  --variants combined short_trip guard_only guarded --travel-jitter 0.15 --quality-noise 0.005 --shared-noise
python3 -m tools.replay_moving_filter results/stage7/batches/dev-1222-{before,after,door,door-v2}/trials/*/attempt-01
```

快速测试的 `combined` 固定复现第二版，`short_trip` 仅改停听，`guard_only` 仅改滤波，
`guarded` 同时修改两者。行程误差按第几次导航配对，独立均匀采样，规划时不可见。
质量误差按观测窗配对，默认只影响质量字段，`--shared-noise` 让所有峰置信度也叠加同一个偏差。
`adaptive` 和 `fresh` 分别对应自适应停听和额外扣除证据年龄。
命令行默认按种子在半秒采样周期内抽取一次起始相位，同一试次沿用该相位。
仅把实际停听或等待区间内的观测计作证据，区间含起点、不含终点。
`--listen-phase 0.5` 固定延迟为半个周期，`--legacy-listen-timing` 用于复现计入动作间隙的旧表。

移动主动策略按导航用时和当前信念的时间戳，用滤波器的自由空间移动模型逐窗
预测到站时的位置分布。预计停车点周围 0.8 m 内的概率质量乘以工程权重 0.75
加入候选效用，到站前不假定会收到新的方向观测。原地停听也按当前位置计算。
该预测只用于排序，无法反映到站后新观测带来的变化。

跨场景确认要求同一区域有相距至少0.45 m的两个视点。当前窗口与历史合格观测在
地图坐标系中的方位差须达到90°。静态声源最多回看20仿真秒，移动声源最多回看
12仿真秒。运行器将实际有效期写入每次试验的 `config.yaml` 和事件日志。
每个确认窗口同时检查估计区域和
机器人自身周围0.8 m内的后验质量，两者均须达到0.65。连续3窗均满足才可确认。
门口先导沿用原单视点规则。历史日志按各自保存的确认配置重放。

以下命令按原定顺序执行4个场景、两种策略。工程批次使用正式运行器，原始结果
位于 `results/stage7/batches/`。新实验使用新批次名，避免复用已有结果。

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.batch_runner run \
  --matrix ros2_ws/src/xunsheng_eval/config/stage6_cross_scene_matrix.yaml \
  --batch-id cross-scene-check-01

PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.analysis results/stage7/batches/cross-scene-check-01 \
  --output results/stage6/analysis/cross-scene-check-01
```

原矩阵使用种子20261217。将矩阵文件名换成 `stage6_cross_scene_independent_matrix.yaml`
并使用新批次名，可在种子20261218上复验相同的8个条件。
`stage6_moving_support_matrix.yaml` 在相同移动拐角场景中按这两个种子分别运行
被动和主动策略，共4次，每次限时90仿真秒。工程矩阵要求至少1.5 GiB
可用空间。报告按离线评分标记误停，超时保留为任务失败。`navigation_stops.csv`
逐次记录导航出发与到达时间、到达时剩余预算、停听窗数、满足方位配对的窗数和最长
确认序列。到达时间空白表示任务结束前没有收到成功回执。
`support_gap_s` 是上一站最后一个有效方位窗到本站首个有效方位窗的间隔，分为
出发前的等待、导航和到达后等待三段。任一站缺少有效方位时该列留空。
间隔满足时限后还要检查方位差、视点间距、区域一致性和连续窗等条件。
`paired_low_robot_posterior` 统计已满足方位配对但机器人附近后验仍低于阈值的窗数，
未启用机器人后验检查的历史试次留空。
`paired_robot_posterior_min` 和 `paired_robot_posterior_max` 给出配对窗内的后验范围。
`transit_error_s` 为导航实际用时减预测用时，旧记录缺少预估时留空。
`arrival_to_listen_s` 从导航成功算至首个 LISTEN 或 WAIT 真正开始执行，
`first_support_delay_s` 则从导航成功算至首个有效方位窗。两者使用仿真秒。
历史两例复验配置为 `stage6_cross_scene_representative_matrix.yaml`，历次结果见
`PROJECT_STATUS.md`。

用以下命令比较主动选点预测与实际首个停听窗。工具按决策编号匹配 `search.log`
和 `events.jsonl`，仅检查已结束批次，输出文件须使用新名称。缺失预测、无到站
回执或未取得停听窗时，相应列留空。`mass_difference` 为首个停听窗的近场后验
减出发时的预测，包含首窗相对到站的时差和停车位置偏差。`age_matches` 将选点用的
方位年龄与评测端最近合格窗的年龄比较，允许 1 ms 误差。

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval python3 -m tools.audit_arrivals \
  results/stage7/batches/cross-moving-forecast-20261219 \
  --output results/stage6/analysis/arrival-audit-01.csv
```

用以下命令绘制[移动拐角批次逐窗确认图](results/stage6/analysis/cross-moving-pair-20261218/confirmation.png)。
图中虚线为各试次记录的机器人附近后验阈值，橙色点表示方位已配对，绿色点表示
通过全部单窗检查。连续确认仍须满足规定窗数。

```bash
MPLBACKEND=Agg python3 -m tools.plot_confirmation \
  results/stage7/batches/cross-moving-pair-20261218 --output /tmp/xunsheng-confirmation.png
```

如需比较同一条轨迹在不同证据有效期下的判定，可对已完成批次运行以下命令。
工具逐条校验原始判定，再对固定的观测序列应用当前规则。`reference` 列对所有
声源使用20秒，`candidate` 列只将移动声源缩短到12秒。首次触发时间为空表示在
已记录的窗口内没有触发。`distance_at_trigger_m` 只在离线判定结束后用最近的
真值样本计算。缺少同步样本时留空。原试次停止后的行为无法从旧日志推断。

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.support_audit \
  results/stage7/batches/cross-scene-check-01 \
  --config ros2_ws/src/xunsheng_eval/config/stage7_trial.yaml \
  --output results/stage6/analysis/support-check-01.csv
```

### 固定路线的地图覆盖检查

在已构建的工作区运行下列命令。输出目录须是新目录。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/local_setup.bash
MPLBACKEND=Agg python3 -m tools.route_coverage --output results/stage6/analysis/route-audit-01
```

程序从预注册首站出发，按车身半径和半个栅格对角线向内收缩自由区，取与首站
四连通的栅格作为检查位置。离线候选保留首站和总停听点数，从地图生成的安全
观察点中每次选择覆盖新增栅格最多的一站，再枚举余下七站的顺序，以首轮行程
最短为准。距离采用禁止斜穿墙角的八邻域栅格路径，不计前往首站和返回首站的路程。
程序只使用开发观察点和先验地图，保留在线固定路线配置。

参见[覆盖图](results/stage6/analysis/fixed-route-coverage-20261218-timed/coverage.png)
和[逐站数据](results/stage6/analysis/fixed-route-coverage-20261218-timed/coverage.json)。
近场覆盖按 0.8 m 半径计算。双视点覆盖要求后站位于近场，两站相隔至少 0.45 m，
理想方位差至少 90°，行程、中间停听和后站连续三窗在静态 20 秒有效期内。
估算忽略障碍对声音的影响、转向、减速、静默和后验误差，只用于比较几何条件。

### 跨场景评分与安全复核

跨场景运行器使用 `stage7_trial.yaml` 中的第 2 版评测配置。窗口按采样时刻
匹配观测、信念和 TF。停听资格取自 LISTEN 或 WAIT 的执行区间，包含开始时刻，
不包含结束时刻。终止复核要求停止服务确认、动作终态和停车后的两帧静止里程计。
缺少必需记录时，报告单列不可评分试次，成功率只使用可评分试次。

重捕获按恢复发声分段。每段最多计一次，最晚到下一次静默或 6 仿真秒，
取较早者。停听期间再次检出单列为 `redetected_segments`。合格重捕获还要求
声学证据至少 0.60，最大后验位置离声源不超过 0.8 m。此时机器人已在声源
0.8 m 内，或随后首个进入执行状态的导航目标相对于出发位置更接近当时声源
至少 0.10 m。后者只检查已启动导航的目标方向，未验证实际行驶进展。
未成功且因试次结束而观察不足的段单列为 `recapture_censored`，从分母扣除。
6 秒和 0.10 m 为工程试用参数，正式试验前需冻结。声源真值仅供离线评分。

碰撞计数来自 Gazebo 车身和左右保险杠接触，间隔不超过 0.10 秒的接触合并。
急停计数取 Nav2 监控器进入 STOP 的次数。激光最小测距和按圆形车身计算的
净空分别保存。旧版缺少的接触、制动和净空数据均留空。以下命令独立检查
近障制动与恢复，再按旧日志的原始确认规则核对终态，按执行时戳复算重捕获。
输出 CSV 使用新文件名，已存在时拒绝覆盖。

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ROS_LOG_DIR="$PWD/logs/stage6/ros" python3 scripts/verify_collision_monitor.py
PYTHONPATH=ros2_ws/src/xunsheng_eval python3 -m xunsheng_eval.rescore \
  results/stage7/batches/cross-* --output results/stage6/rescore-check.csv
```

短时限配对检查用 `stage6_evidence_matrix.yaml`，种子 20261219，
时限 24 仿真秒。参见[两条工程试验](results/stage6/analysis/evidence-v2-20261218/report.md)
和[历史复算表](results/stage6/review-20261218/rescore-v2.csv)。

`stage6_branch_matrix.yaml` 在门口长静默环境用 20261220 和 20261221 两个工程种子
检查静止源三种策略、两项消融和移动源两种策略，共 14 次。时限同为 24 仿真秒，
用于检查启动、终止、同步、停车和复算。参见[联调报告](results/stage6/analysis/cross-branches-20261219/report.md)。
报告标题取自批次清单中的矩阵名，工程批次可沿用正式分组名称进行配对分析。

`stage6_static_long_matrix.yaml` 将静止门口开发场景的长静默时限扩展到 180 仿真秒。
工程种子 20261222 和 20261223 各串行执行被动方位、固定路线和主动策略。
主动策略复验使用 `stage6_static_long_active.yaml`，新开发种子 20261224、20261225 使用
`stage6_static_long_fresh.yaml`。在试次目录的 `search.log` 中搜索 `pair_checks`，
可按决策编号查看候选路径获得互补视点优先权的情况。新版日志在具备方位和间距时
同时记录净空、时限和互补区域概率的限制。CSV 中 `reason` 保留首项，`checks` 用
`+` 连接各项，分类计数可能重叠。`clearance` 表示未达到优先净空，基础候选点仍可按
普通效用入选。起点、终点净空和沿路径首次达到最小净空的里程均为米，旧日志留空。

用以下命令逐项匹配主动策略的候选检查与 Nav2 路径净空，包含网格点和命名地标。
输入批次须有 `pair_checks` 记录，输出文件须为新文件。

```bash
python3 -m tools.audit_pair_checks results/stage7/batches/static-fresh-20261219 \
  --output results/stage6/analysis/static-fresh-20261219/pair_checks.csv
```

下面的离线检查从每条静止源导航的决策时刻计时，直到 Nav2 成功回执。
它比较日志中的预测和同一路长除以 0.30 m/s 的旧估算，误差为实测减预测。
没有成功回执的导航保留空值，平均绝对误差只使用两种预测和回执都齐全的记录。

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval python3 -m tools.audit_static_transit \
  results/stage7/batches/cross-static-long-20261219 \
  --output results/stage6/analysis/static-transit-check-01.csv

python3 -m tools.audit_bearings results/stage7/batches/cross-static-long-20261219 \
  --output results/stage6/analysis/bearing-check-01.csv
```

方位表按每个合格方位窗能否找到前序视点分类。依次检查是否有间距足够的前序视点、
是否在有效期内、估计区域是否一致、方位变化是否达标。每个窗只计入首个未通过的条件，
或记入 `paired`。其中同时满足近场和后验等条件的窗口另计入 `all_gates_passed`。
该列是窗口总数，确认还要求连续通过三窗。两项检查都只读取已完成批次的事件记录。

## 阶段7冻结实验

正式矩阵位于
`ros2_ws/src/xunsheng_eval/config/stage7_matrix.yaml`，固定展开为160次：
96次核心策略、32次消融和32次移动声源实验。同一配对块共享起点、场景、
活动模式和随机种子。静态验收会检查 48 个主动对照任务及其配对策略、起点车身净空、
声源运动类型、活动计划和轨迹线段是否在已知自由区。地图检查只判断几何条件。
`verified_clean_revision` 为 false 时仍可预演，正式运行须先冻结并核实干净版本。

```bash
bash scripts/verify_stage7.sh

PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.batch_runner plan \
  --matrix ros2_ws/src/xunsheng_eval/config/stage7_matrix.yaml \
  --batch-id formal-01
```

要统计与某次预演使用相同运行输入的工程种子，可在已构建并加载的 ROS 环境中执行
以下命令。预演目录内的 `manifest.json` 用作输入摘要基准。按场景、间歇模式和策略
统计完整工程批次中可评分的不同种子，包含超时，排除正式实验。表格未区分起点和时限。

```bash
python3 -m tools.check_formal_plan --preview results/stage7/batches/formal-01 \
  --coverage results/stage6/engineering-coverage-01.csv
```

正式执行要求 Git 版本可核实、工作树干净且可用磁盘不少于8 GiB。任务超时和算法失败是有效
实验结果，不会选择性重跑，只有基础设施故障允许有限重试：

```bash
PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.batch_runner run \
  --matrix ros2_ws/src/xunsheng_eval/config/stage7_matrix.yaml \
  --batch-id formal-01

PYTHONPATH=ros2_ws/src/xunsheng_eval \
python3 -m xunsheng_eval.batch_runner resume \
  --matrix ros2_ws/src/xunsheng_eval/config/stage7_matrix.yaml \
  --batch-id formal-01
```

## 场景与安全回归

开发版按展开的 URDF 计算 12 块保险杠的 48 个角点，最远约 0.181401 m。
规划器、两个 Nav2 代价地图和新试次激光净空使用向上取整的 0.182 m 半径。
冻结试次继续使用原半径 0.1745 m。地图净空按折线到占据和未知栅格方块的最小距离
减去车体半径计算，包含地图外侧、实际起点和 Nav2 末点到请求目标的短线段。
净空小于零的候选路径会被排除。雷达只能覆盖扫描平面，地图也可能与仿真场景不同，
判断实际接触时仍需检查传感器记录。

开发版卫生间坐便器的静态碰撞和显示共用 `meshes/toilet.dae`。地图、声源真值和
Nav2 规划输入保持原样。仿真中的 `/cmd_vel` 经过 `drive_guard` 后，由
`/drive/guarded_cmd_vel` 送入 Gazebo。三个接触话题均连接后才允许行驶。
车身或保险杠接触后锁定停车，直到本次仿真实例退出。传感器断连同样锁定停车，
并记录为基础设施异常。速度命令超过 0.5 仿真秒未更新时输出零速度。
单次 Nav2 目标若连续 30 仿真秒没有达到 0.10 m 的位移，执行器请求取消并等待回执。
开发版全局代价地图的膨胀半径为 0.40 m，局部为 0.20 m。保留局部预测碰撞检查和接触锁停。

完整导航复验时，在没有其他仿真实例运行的项目根目录执行以下命令。新目录必须尚未创建，避免覆盖历史记录。

```bash
XUNSHENG_BASELINE_DIR="results/stage6/navigation-$(date +%Y%m%d-%H%M%S)" \
  flock -n "$PWD" bash scripts/verify_stage1_baseline.sh
```

独立目录包含本轮日志、`navigation_baseline.json` 和 `clearance.csv`。即使路线中途失败，也会核对已记录的目标顺序、到达误差和里程计轨迹。净空以仿真里程计与先验地图对齐为前提。负值提示复核碰撞盒、接触传感器与地图配准，单独统计。

串行复验使用 [6 条卫生间回归矩阵](ros2_ws/src/xunsheng_eval/config/stage6_contact_regression.yaml)。
先复查原种子 20270104 的三个策略，再检查工程种子 740001。单独核对目标、接触双方、
进展、动作终态、停机回执和原始重放。保留失败和超时。
[两轮逐条对照](results/stage6/iterate-1224b/contact-compare.csv)共 12 条，2,900 个观测窗均通过重放，无接触、急停或误停。两轮各确认 2 条。扩大膨胀半径后 13 个导航点全部到达，卫生间复验仍出现一次 Nav2 请求回执超时。详见[轨迹与异常复核](results/stage6/iterate-1224b/report.md)。
新试次在 `attempt-XX/replay/` 保留失败、不完整记录及每个声源场景首条成功的 MCAP。
回放包括动作、声学观测、5 Hz 里程计与激光，以及每个碰撞传感器最高 10 Hz 的接触消息。
正式试次运行器在评分后向本次目录写入 `recorder.stop`。记录器完成当前回调后关闭文件，运行器等待退出并检查返回码。每次尝试使用全新目录。仿真器退出异常、记录器退出异常与机器人停车回执分开核查。
原始接触仍逐事件写入 `truth.jsonl`。历史数据缺失的话题无法补录。

同步模式按时间顺序等待里程计和 TF。里程计时间戳不得晚于声学窗口，允许最多
250 ms 的滞后。等待满 1 仿真秒仍缺少输入时，任务记录缺失通道、时间戳和延迟，
按基础设施异常处理，避免用后续窗口填补缺口。

## 评测位置与发声窗指标

按精确仿真时间戳连接窗口与声源真值。每个发声窗取位置边缘后验最大值，平局时
沿用滤波器的首个最大值规则。包括未检出时刻的估计。逐试次记录发声窗数、漏检数、
漏检率、定位误差中位数、上下四分位数、四分位距和并列次数。没有发声窗时比例与
误差留空。原有全窗未检出比例和终点误差保留。汇总按试次等权，配对按布局、
间歇模式与位置来源分层。单个配对不估计置信区间。

复算表保留原判定 `near_confirm_success`。只有原判定成功且接触段数为零时，
`contact_free_success` 才为真。旧版缺少接触覆盖或没有有效判定时留空。

| 位置来源 | 用途 |
|---|---|
| `development` | 开发与标定 |
| `threshold_review` | 冻结前阈值复核接触过的两处位置 |
| `legacy_holdout` | 原矩阵另外两处留出位置，其中卫生间另用于故障复验 |
| `reserved` | 新留出矩阵专用，禁止工程调参或制图 |
| `moving` | 移动源独立统计 |

[独立静止评测矩阵](ros2_ws/src/xunsheng_eval/config/reserved_matrix.yaml)包含 4 个新声源位置、
2 个起点、2 种间歇模式，16 个任务各运行三个策略和两个消融，共 80 条。位置按地图几何选取，
与已登记位置至少相距 1.2 m。矩阵预检要求初始非视距，按含保险杠的 0.182 m
圆盘检查四连通性。另加 5 cm 仅用于测试通道敏感性。预检同时给出到达声源点的
最大净空范围，以及额外余量下到达 0.8 m 确认范围的必要条件。各位置取两个起点
中较难的结果。细分路线网格时，原始占据格边界保持不变。网格半对角线仅约束
离散误差，无法覆盖地图误差、跟踪误差或转向动力学。
该矩阵与原 48 条消融复验分开。预检通过后还需要干净版本和串行仿真复验。

以下命令只执行静态检查或补算已完成试次，输出使用新目录。

```bash
bash scripts/verify_stage7.sh
source ros2_ws/install/setup.bash
python3 -m tools.check_formal_plan --reserved --subdivisions 4
out="$(mktemp -d results/stage6/active-windows.XXXXXX)"
PYTHONPATH=ros2_ws/src/xunsheng_eval python3 -m xunsheng_eval.rescore \
  --completed-only results/stage7/batches/formal-01 --output "$out/windows.csv"
```

## 独立消融复验和静默期开发选项

在跑的 `formal-01` 使用冻结提交 `44d6554`。其消融组同时改变了方位记忆、圆弧候选、
终点净空扣分和路径查询周期，因此这 32 条只用于整体策略比较。主工作区的分析工具会在
该版本的报告中标明这一限制。不要跨版本拼接主动参考。

[独立矩阵](ros2_ws/src/xunsheng_eval/config/paired_ablation_matrix.yaml)沿用原 16 个静止任务块，
每块分别执行完整主动策略、去掉位置条件化、去掉活动模型，共 48 条。新版本三种策略共用停听
证据处理、候选生成、净空代价和查询时序。以下检查只读输入，核对任务配对、场景和起点。

```bash
source ros2_ws/install/setup.bash
python3 -m tools.check_formal_plan --paired-ablation
```

目前仅完成预检。待在跑批次结束、独立版本冻结且工作树干净后，使用新的批次名串行执行。
`verified_clean_revision` 需为 true，磁盘至少余 8 GiB。恢复中断批次时将 `run` 改为 `resume` 并保留原批次名。

```bash
python3 -m xunsheng_eval.batch_runner run \
  --matrix ros2_ws/src/xunsheng_eval/config/paired_ablation_matrix.yaml \
  --batch-id paired-ablation-01
```

运行器每次 `run` 或 `resume` 的首个新试次都重新构建、制图。同一次串行执行内，运行器逐次
检查版本、运行输入和矩阵，准备脚本校验安装文件和地图摘要。安装文件变化时重新构建并使地图
缓存失效，地图损坏时重新生成。每个尝试目录都有单独的地图副本，`build.log` 和
`observability.log` 记录是否命中、耗时和摘要。直接调用脚本且无会话标识时不复用。

静默期提前靠近仅供开发场景验证，默认关闭。开发启动 `active_search.launch.py` 时可追加
`silent_approach:=true support_age_limit_s:=20.0 require_nav2_paths:=true`，使用静止声源和活动模型。
规划器用当前活动后验、实际窗长、停稳时间和信念滤波器的转移概率，估算到站后连续三窗发声的机会。
它不读取未来发声计划或仿真真值。已有及时互补视点时优先走原路径。仅在当前活动概率低于 0.25、
信念未过期、当前位置附近概率低于 0.65、预期停点附近概率至少 0.65、实测路径风险为零、
预算包含到站停听且连续发声概率至少 0.40 时，才允许这一额外动作。0.40 是待验证的规划参数。
评分仍要求满足全部确认条件并持续三窗。两批正式矩阵均未开启此选项。

### 开发实验中的到站停听与发声预测

`active_search.launch.py` 的 `settled_arrival_listen` 默认关闭。独立开发运行时加
`settled_arrival_listen:=true`，对静止声源的被动方位、固定路线策略启用延长到站停听。
启用时需要栅格地图和有效的观测窗长。到站预留时间取原配置与“停稳时间 + 三个观测窗”的较大值。
当前窗长 0.5 秒、停稳时间 1.5 秒，故预留 3 秒。查路前和取得 Nav2 路径后均检查预算。
实际晚到时停听不超过剩余时间。普通原地等待、转向、移动声源和主动策略保持原行为。
本选项会改变基线策略的停留时间和可选路径，须单独记录，禁止混入冻结批次。

下面的离线实验只用开发场景，依赖已构建的本地工作区与阶段 3 开发地图。
每次使用新目录，保留原有实验记录。

```bash
source ros2_ws/install/setup.bash
out="$(mktemp -d results/stage6/development.XXXXXX)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for mode in fixed jitter; do
  nice -n 19 python3 -m tools.experiment_silent_forecast --validate --stress "$mode" --output "$out/$mode.csv"
done
nice -n 19 python3 -m tools.experiment_arrival_listen --output "$out/aligned.csv"
nice -n 19 python3 -m tools.experiment_arrival_listen --offset --output "$out/offset.csv"
```

发声预测比较原马尔可夫模型、原历史方法和带周期检查的历史方法。后者要求检测序列在一个和两个
周期处都有正相关，半周期处为负相关，证据不足时退回马尔可夫预测。它仅用于离线实验。
`brier` 为预测概率与实际三窗发声标签的均方误差，汇总时以 `samples` 加权。
`true_passes / three_active` 表示实际连续发声机会中通过 0.40 门槛的比例。

停听实验指定两个相距 1 米的观测点，按相同声学样本和后验比较到站后 2 秒和 3 秒内是否触发确认。
第一站停听 5 秒，站间移动只推进先验。两组均随机改变各段发声与静默时长。
`--offset` 使用另一组种子，将行程时间在标称值附近随机增减至多一个窗长。
`dwell_s` 截止于确认采样或停听上限。实验不运行 Nav2，无法估算改动后的整条任务成功率。

## 阶段 8 分析与交付

**阶段 7 恢复批次已完成，阶段 8 继续暂停。** 160 条正式记录均已评分和重放。自动交付服务已停止，未经用户明确授权不生成或发布正式报告。

[既有联调演练](results/stage8/release-check-01/overview.md)仅用于核验执行、记录与分析流程，覆盖 88 条试次和 4,224 窗。

### 复现与检查

使用 Python 3.12 和 PyYAML。从源码调用交付工具时，默认核验正式批次，加 `--engineering` 只处理
联调批次。以下示例在新目录重建联调报告，并与已交付版本比较。核验不依赖 ROS 或 Gazebo。

```bash
PYTHONPATH=results/stage8/release-check-01/source \
  python3 -B -m xunsheng_eval.delivery --engineering --output results/stage8/recheck-01
diff -qr results/stage8/release-check-01 results/stage8/recheck-01
(cd results/stage7 && sha256sum --check --quiet ../stage8/release-check-01/inputs.sha256)
(cd results/stage8/release-check-01 && sha256sum --check --quiet SHA256SUMS)
```

交付程序检查冻结文件摘要、矩阵展开顺序、任务身份、实际配置、最终尝试和两份汇总表，
再使用原始事件和独立真值重放，逐项核对评分和重放表。中途失败会清理临时输出。试次超时是有效结果。
原始试次表的 `deadline_s` 为 0 表示使用默认时限，分析表中的 `effective_deadline_s` 为实际时限。

- `overview.md` 提供中文概览、逐试次图表链接、仿真边界和实车迁移清单。正式版另列各组附近确认率配对差值。
- `trials.csv`、`aggregate.csv`、`paired_differences.csv`、`navigation_stops.csv` 分别提供试次指标、分组统计、配对估计和停点诊断。
- `report.md` 索引未通过的试次。`figures/` 中轨迹按地图米制等比例绘制，熵曲线横轴为相对于任务同步起点的仿真秒。
- `verification.json` 记录冻结提交、输入摘要、分析环境与核验数量。`source/` 保存本次分析源码。
  原始记录仍位于阶段 7，归档时需一起保存，见 [归档规则](results/README.md)。

通用分析命令 `python3 -m xunsheng_eval.analysis` 仍可用于探索其他批次，允许处理部分数据。正式验收使用上述交付工具。

## 阶段 6 联调与阶段 7 串行执行

在已构建、已加载 ROS 环境的独立干净工作树中，先归档矩阵与版本，再执行以下命令。

```bash
python3 -m tools.run_release --plan
python3 -m tools.run_release
```

`release-check-01` 按 `stage6_release_matrix.yaml` 对 44 个场景与策略组合各跑两个独立工程种子。
每组短静默和长静默各一次，每次上限 24 仿真秒，仅用于检查执行、停机、同步与重放。
不同策略在同一块共享输入。此批次不用于比较策略或调参。全部联调结果可核验后，
`formal-01` 按原矩阵执行 160 次正式实验，随后复算原始记录。两批各自保存在
`results/stage7/batches/` 下，逐条更新 `summary.json` 和 `summary.csv`。
如进程中断，检查日志并确认旧批次已退出后，在同一工作树重新执行第二条命令。
已记录的任务失败和超时不会重跑。
