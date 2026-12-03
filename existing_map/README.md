# 现有先验地图

本目录单独保存从虚拟机现有 `semnav` 工程复制出的已完成地图。原文件未移动、未修改。

## 文件

- `apartment_v9_furnished_map.yaml`：ROS 2 Nav2 map_server 地图配置。
- `apartment_v9_furnished.pgm`：占据栅格地图原图，333 × 278 像素。
- `apartment_v9_furnished_preview.png`：仅供快速预览，不参与 Nav2 加载。

## 地图参数

- 分辨率：0.05 m/像素
- 原点：`[-1.500, -3.200, 0]`
- 模式：`trinary`
- 占用阈值：0.65
- 空闲阈值：0.196
- 理论覆盖范围：16.65 m × 13.90 m

## 来源

- 原配置：`/home/rufus-dargon/projects/semnav/maps/apartment_v9_furnished_map.yaml`
- 原栅格：`/home/rufus-dargon/projects/semnav/maps/apartment_v9_furnished.pgm`
- 复制日期：2026-12-02

## SHA-256

- YAML：`2b16052959e3a11fc0d086b001aad7538065cc6ef6052291ba297963d625c255`
- PGM：`81c79943b10ceb8408c30f062fe232e270e5d535e5822577399f50db90de3a05`

