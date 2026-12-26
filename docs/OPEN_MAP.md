# OpenStreetMap 在线与离线使用

## 1　手机直接查看

流动站 B 点“开放地图”，检查自动填入的基站 A 的 WGS84 经度和纬度。可替换成已测基站坐标。点“联网查看”后，手机按可见区域请求标准地图，能缩放、拖动和跟随。未选此功能不会为此下载地图。系统定位提供的基站原点有误差，图上坐标会随之偏移。更换场地、移动或更换基站后请重新打开并检查原点。

在线窗口为 8192 × 8192 局部像素，Web Mercator 缩放等级 15～19。比例根据输入纬度估算。蓝线表示原始融合轨迹，开放路网不参与纠偏。拿不到在线瓦片时可等网络恢复后点“重试”。服务器限流期间，重试仍遵循退避时间。应用按响应头缓存并在过期后尝试条件请求，缺少缓存时效时按 7 天处理。后台没有地图批量下载任务。瓦片坐标会向服务端透露所看区域。

## 2　已验证的离线示例

在“高清地图 ▾”中选“杭州西湖 · 开放地图示例”，或导入 [Hangzhou-OSM-demo.zip](../maps/Hangzhou-OSM-demo.zip)。两种方式使用同一份已打包数据。手机不必联网。位置是公开的杭州西湖东岸样例，不代表使用者、真实基站或作业现场。仅作演示，不叠加真机坐标。

| 项目 | 内容 |
|---|---|
| 来源 | [Geofabrik 浙江 OSM 提取文件](https://download.geofabrik.de/asia/china/zhejiang.html)，PBF 内记录的复制时间为 2026-12-22 21:21:12 UTC |
| 参考原点 | 经 120.157°、纬 30.253°，WGS84 |
| 图幅 | 东西、南北各 640 m，4096 × 4096，0.15625 m/像素，5 级共 341 张瓦片 |
| 制图 | 先取半宽 335 m 的候选区，再以半宽 320 m 绘制。提取 215 条几何记录，其中含水面多边形。绘出 3 组水域、73 个其他面、98 条线、11 个道路名称 |
| 使用边界 | 道路宽度和配色是制图符号。水域中的浅蓝灰线为隧道。不能据此判断地表可行驶性。署名和数据许可见下文 |

## 3　电脑获取离线数据

在项目根目录运行。需要 Python 3.10+、Pillow，区域 PBF 路径还需要 osmium 4 或更新版本。若本机已有项目隔离依赖目录，可将其临时加入当前 PowerShell 的 Python 搜索路径。

```powershell
if (Test-Path -LiteralPath .local/osm-tools) { $env:PYTHONPATH = (Resolve-Path .local/osm-tools).Path }
python -B -c "import PIL, osmium"
```

缺少依赖时可在所选 Python 环境执行 `python -m pip install Pillow 'osmium>=4'`。以下两种数据入口任选。将示例经纬度同时替换为实测基站位置，`--half` 是图幅半宽，单位米。用 `--demo` 做预览，确认作业现场坐标后去掉该参数才能显示实机轨迹。建议新制地图使用不同的输出文件名。

### 区域 PBF 下载及本地制图

本次已跑通此路径。每个区域下载一次即可反复离线裁图。以下是复现示例的命令，数据源更新后地物可能改变。请为 `--output` 的中间 JSON 使用新文件名。大区域会占用较多内存和时间。

```powershell
New-Item -ItemType Directory -Path .local -Force | Out-Null
Invoke-WebRequest -Uri https://download.geofabrik.de/asia/china/zhejiang-latest.osm.pbf -OutFile .local/zhejiang.osm.pbf
python -B tools/pbf_region.py .local/zhejiang.osm.pbf --lon 120.157 --lat 30.253 --half 335 --output .local/lake.json
python -B tools/open_map.py --input .local/lake.json --lon 120.157 --lat 30.253 --half 320 --pixels 4096 --name "杭州湖滨示例" --demo --output .local/lake-preview.zip
python -B tools/prepare_site_map.py --verify .local/lake-preview.zip
```

可从 [Geofabrik 下载目录](https://download.geofabrik.de/)选择其他地区。工具只处理常见道路、建筑、绿地、铁路、水系等，额外处理 PBF 中的多边形水面和内环。部分关系、建筑洞、层级、交通限制与文字可能被简化或省略。全图只提供一层参考底图。

### 小区域公开查询

```powershell
python -B tools/open_map.py --lon 120.157 --lat 30.253 --half 220 --pixels 2048 --save-json .local/lake-query.json --demo --output .local/query-preview.zip
```

未指定 `--input` 时向 overpass-api.de 发起一次小范围查询。此模式向服务端发送范围，仅选择带标签的 way，未闭合的多段湖岸等可能缺面。返回体上限 32 MiB，半宽上限 1000 m，支持 1024、2048、4096 像素。不可用时保留原有 ZIP。当前环境的一次查询返回 HTTP 502，所以交付示例使用了上面的区域下载路径。不要把公共实例用作高频批处理后端。重复使用已保存的几何 JSON 时加 `--input` 即可离线制图。

## 4　需要精度修正时

两个开放地图入口都把普通道路作为背景，不自动生成约束路线。场地级精度需要可靠基站坐标、可核验的比例尺和独立实测的通行路线。用[控制点标定](MAP_CONTROL_POINTS.md)和[实测地图打包](MAP_PACK.md)制作专用图。路线宽度、轨迹到中心线的偏离和地图配准误差会影响结果。用[同点日志](MAP_EVALUATION.md)检查修正覆盖率和误差。

## 5　数据归属

[© OpenStreetMap contributors](https://www.openstreetmap.org/copyright)，数据按 [Open Database License 1.0](https://opendatacommons.org/licenses/odbl/1-0/) 提供。OSM 数据的许可与项目源代码许可分别适用。转交底图请保留署名。若分发衍生数据库，需依照 ODbL 的相应要求处理。示例 ZIP 为本地绘出的底图及其元数据。参考 [OSM 在线瓦片使用规则](https://operations.osmfoundation.org/policies/tiles/)和 [Overpass 公共实例使用建议](https://dev.overpass-api.de/overpass-doc/en/preface/commons.html)。
