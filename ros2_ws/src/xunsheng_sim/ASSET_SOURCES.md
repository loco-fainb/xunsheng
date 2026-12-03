# 仿真资产来源

复制日期：2026-12-02

## 世界

- 当前文件：`worlds/apartment.world`
- 来源：`/home/rufus-dargon/projects/semnav/src/semnav_bringup/worlds/apartment.world`
- SHA-256：`a43d4b3c69825388e1c26502975a86c21c6781104412e43f21fd493296e8782e`

该世界与 `existing_map/apartment_v9_furnished.pgm` 来自同一套公寓几何配置。墙体、门洞和地板直接嵌入 SDF，家具通过 `model://` 引用本包 `models/` 中的18个本地模型。

## 家具模型

模型复制自：

`/home/rufus-dargon/projects/semnav/src/semnav_models/official_models/`

仅复制 `apartment.world` 实际引用的模型目录，不依赖原工程运行。
