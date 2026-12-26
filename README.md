# 999ROBOT 双手机融合定位 2.3

[![999ROBOT Hub](https://img.shields.io/badge/999ROBOT-Project%20Hub-2563eb.svg)](https://github.com/zhangdong-cheku/999ROBOT)
[![Android](https://img.shields.io/badge/Android-10%2B-0f766e.svg)](#两机启动)
[![License: GPL v2 + NO CLAUDE](https://img.shields.io/badge/License-GPL%20v2%20%2B%20NO%20CLAUDE-red.svg)](./LICENSE)
[![Commercial License](https://img.shields.io/badge/Commercial-单独开发者授权-d97706.svg)](#开源与商业授权--license--commercial-licensing)

Android 10+ ARM64 测试包为 `dist/DualPhoneDgps-2.3.0.apk`，内置 ORB-SLAM3 与离线词典。视觉跟踪可在手机 B 独立运行。使用双机差分时两台安装同一版。手机 A 固定在场地原点，手机 B 装在 999ROBOT 上。流动站给出相对基站的东、北、天坐标、速度、轨迹、误差椭圆、观测龄期和实际参与融合的来源。坐标参考点在手机附近。车体中心和轮轴位置还需要安装偏移量。

**先看 [双机安装、标定和验收](./docs/FUSION_V2.md)。** 该版本通过自动测试和签名校验，仍需在具体手机、支架和场地上测量精度。界面中的厘米级为模型分级，不能代替独立真值。

## 2.3 ORB-SLAM3 三维跟踪

在 **流动站 Rover → ORB-SLAM3** 选择“单目 + IMU”或“纯视觉”。后摄朝向有远近层次的静态场景，缓慢横移制造视差。首次启动需额外约 145 MB 存储。原有地面 VIO、圆靶与 ORB-SLAM3 分别使用同一后摄。

- **单目 + IMU** 提供局部三维位置与水平轨迹。惯性尺度初始化后，满足可靠双差轨迹配准，或使用机型标定和实测控制点对齐，方可向融合器提供水平位置。
- **纯视觉** 只报告相对轨迹，尺度未知。两种模式的三维地图均在本次会话结束时释放。需要保存并重载地面地图时使用下方地面 VIO。

[操作、日志与验收](./docs/ORB_SLAM3.md) · [相机和 IMU 标定](./docs/ORB_CALIBRATION.md) · [上游与许可](https://github.com/UZ-SLAMLab/ORB_SLAM3#1-license)

## 2.2 无 GPS 和圆靶的地面视觉惯性定位

[安装、论文、实现和验收](./docs/VIO_GUIDE.md) · [视觉特征及实拍纹理回放](./docs/VIO_FEATURES.md) · [惯性传播](./docs/VIO_IMU.md) · [关键帧与重定位](./docs/VIO_SLAM.md) · [日志评测](./docs/VIO_EVALUATION.md)

1. 将手机 B 刚性安装，后摄朝下，实际量取镜头到近似水平地面的垂直高度。打开“流动站 Rover”→“新建视觉地图”，以毫米输入实测高度。授权相机，静止一秒。无需先开启 GPS。
2. 在纹理丰富的地面慢行。应用跟踪局部 X、Y、偏航，保存地面特征关键帧，回到旧区域时检查回环。画面变差仅允许最多 0.32 秒短时惯推，之后须重新匹配。地图保存在应用私有目录，不保存相机照片。
3. 选“加载重定位”→“只定位”或“继续建图”。先将相机放回拍过的区域。按“标尺起点”和“标尺终点”核验独立已知长度。换场地、换机位、改高度后重新建图。
4. 局部地图的初始 X 向右、Y 向前。用“对齐场地”输入实测控制点和真北方位，或让程序配准满足条件的双差轨迹，再叠加到实测底图。未配准时不输出虚构的经纬度。

适用于固定高度、平地和低速小车。该模式采用二维地面特征 SLAM，无法凭空辨别无纹理、同花纹或完全变化的场地。三维跟踪请切换到 ORB-SLAM3。公开实拍地面纹理与模拟运动的组合回放已通过，真机精度和吞吐量有待现场验证。

## 高清地图与观测可靠性

[逐项论文、工程实现与测试对照](./docs/RESEARCH_AND_MAPS.md)覆盖原始 GNSS、惯性、地磁、差压、视觉、UWB、Wi-Fi RTT、蓝牙、声学及系统位置。改动聚焦异常观测识别和降权。正常轨迹上有些指标略有退化，具体见下表和故障注入记录。

| 在流动站选择 | 用途 |
|---|---|
| 高清地图 ▾ → 室内示例 | 预览 4096 × 3072 的 1 cm/像素虚拟场地，双指缩放，拖动平移 |
| 高清地图 ▾ → 杭州西湖 | 预览[内置西湖东岸开放地图](./maps/Hangzhou-OSM-demo.zip)，640 × 640 m，数据来自 [© OpenStreetMap contributors，ODbL](https://www.openstreetmap.org/copyright) |
| 导入 ZIP | 导入[室内楼层图或室外正射图](./docs/MAP_PACK.md)。图纸倾斜或比例未知时先做[控制点标定](./docs/MAP_CONTROL_POINTS.md) |
| 开放地图 | 确认基站 WGS84 经度、纬度后查看 [OpenStreetMap](https://www.openstreetmap.org/copyright)。需要离线使用时可[下载开放矢量地图](./docs/OPEN_MAP.md)制图 |
| 路线约束 | 仅在已测地图、方向、原点和路线一致时开启。过路口、平行通道歧义和观测失效时暂停。蓝色为原始融合，绿色为地图修正，支持[同点日志对照](./docs/MAP_EVALUATION.md) |

在线底图按可见区域请求瓦片，服务方可推断大致位置。公开道路默认只显示。**图片每像素 1 cm 不代表机器人误差 1 cm**。模拟视觉观测配合正确地图时，88 个配对点的二维 RMSE 从 8.82 cm 降至 3.45 cm。将同一路线错放 22 cm 后，误差增至 19.09 cm。现场应先用独立检查点验证。

## 两机启动

1. 两机连接同一个可信局域网。进入“硬件体检”并启动，检查数据是否持续更新。切换角色会终止旧会话。
2. A 选“基准站 Base”，固定后启动。B 选“流动站 Rover”，启动并确认收到基站。需要限制广播时在 A 上指定 B 的 IPv4，在 B 上指定 A 的 IPv4。
3. 室外有共视连续载波时，在 B 点“已知起点”，按实测填写东、北、天偏移（米）。两机保持静止，等 3 个有效历元。标定中断或移动基站后需重做。
4. 室内可在 A 上显示圆靶，在 B 上打开“视觉辅助”并用已知距离定标。无线辅助需要两端打开并授权。声学实验每轮单独启动。只有距离时无法解出完整方位。
5. 测精请在标定之外选独立点，使用 B 的“3分钟快测”或“录日志”。超过 6 秒没有完整位置观测时停止输出推算坐标。系统位置可用时仍可能维持粗定位。

## 动态选择观测

| 来源 | 进入计算的条件 | 不可用时的行为 |
|---|---|---|
| 双机原始 GNSS | 同星同频配对，按 GPS 周内时对齐，用基站多普勒补偿。支持 GPS L1/L5、北斗 B1I/B1C/B2a、Galileo E1/E5a、QZSS L1/L5 | 载波不连续时剔除相位，几何退化或时钟断裂时重置相关状态 |
| 系统 GPS 或网络位置 | 两端均有新鲜位置且精度字段有效，优先 GPS。将短基线投到本地 ENU | 只作粗定位，缺高度时显示 `--` |
| 姿态、IMU、地速 | 优先旋转向量和线加速度。允许重力、磁力计和原始加速度替代。地磁模型修正磁偏角，缺参考时标记磁北 | 无可靠姿态时暂停 ENU 加速度积分。仅在低振动且有低速证据时施加零速约束 |
| 气压 | 先用已知起点或可信差分高度建立参考，消除初始偏置 | 失去基站气压时降低单机气压权重，参考过期后停用 |
| ORB-SLAM3 | 后摄，惯性模式要求加计、陀螺及统一时间戳。已配准的米制水平位置可用于融合 | 纯视觉仅相对定位。失跟或坐标修订后清除旧配准 |
| 地面 VIO | 后摄 YUV、与 IMU 同时基的时间戳、加计和陀螺、实测安装高度 | 独立建图与重定位。失跟时停止新增关键帧。与圆靶模式择一使用 |
| 摄像头与屏幕 | 检测基站同心圆，结合成像尺度、姿态与视线计算相对坐标 | 无可靠视线时仅作斜距，畸变、强倾斜或识别不稳定时跳过 |
| 系统测距 | 两台 Android 16+ 手机协商 UWB、蓝牙信道探测、Wi-Fi NAN RTT、蓝牙 RSSI 等可用技术。UWB 高置信双角度与同步姿态可提供方向 | 协商失败时其他可用源继续。旧系统使用单独的 Aware RTT 与 BLE 通道 |
| 近距无线与声学 | Wi-Fi Aware + RTT 直测、BLE RSSI 粗估、前台双向短音测距 | 仅有距离时沿已有基线修正。强观测活跃时抑制 RSSI，声学仅用于静止近距实验 |

设备清单是本机能力，活跃来源反映近期进入解算的观测。每个来源独立检查时间戳、范围、质量和残差。系统位置和原始差分存在相关性，优质观测存在时暂停粗位置更新。相机、麦克风须主动开启。未经实测请勿按界面等级直接放行无人行驶或自动对接。

## 解算与验证

- `DgpsEngine.java` 维护相对位置、速度及各信号的浮点相位偏置。按连续性和几何条件应用双差伪距、载波、TDCP 及已知起点约束。GPS L1 C/A 广播星历解码有效时使用轨道计算视线，其余依赖有效卫星方位和仰角。
- `FusionEngine.java` 使用六状态松耦合 EKF。卫星解独立更新，惯导只在融合层传播。延迟位置按测量时间回推，距离使用球面径向雅可比。单独的距离、气压、速度不能刷新完整位置的有效期。
- `PrecisionJudge.java` 和 `RadarPlotView.java` 分别负责误差分析和实时显示。水平 2DRMS 为 `2√(Pee+Pnn)`，95% 椭圆半轴取水平协方差主轴标准差的 2.4477 倍。实测 P95 则需由独立真值和误差样本计算。

| 固定随机种子的仿真场景 | 样本 | 水平 RMSE | 水平误差 P95 |
|---|---:|---:|---:|
| 双频差分内核，冷启动，无已知点 | 120 | 25.1 cm | 37.5 cm |
| 双频差分内核，已知点标定 | 117 | 0.8 cm | 1.2 cm |
| 双机卫星 + 惯导联合移动仿真，已知点标定，途中漏 1 帧 | 880 | 3.8 cm | 6.9 cm |

各行轨迹和采样频率不同，不能直接相减来衡量融合收益。联合仿真采用基站二进制编解码、35 ms 双机异步、60 ms 接收延迟、1 Hz GNSS、50 Hz 带偏差和噪声的 ENU 加速度，在第 4 至 92 秒按 10 Hz 对比真值。漏帧段峰值 10.6 cm。后续 8 秒长中断单独验证推算过期和冷恢复。该轨迹没有模拟真实天线、姿态估计、无线或光学通道的全部误差。屏幕和日志约 4 Hz 更新。

## Windows 构建与日志评估

默认 ARM64 版另需 Android SDK 中的 NDK 28.2.13676358 和 CMake 3.22.1，首次构建会下载约 1 GB 依赖。使用 `python -B build.py --lite` 可构建不带 ORB-SLAM3 的通用轻量版。沿用本地无 Gradle 工具链，使用 Python 3.10+、JDK 17、SDK Platform 36、Build Tools 35.0.0。可设置 `JAVA_HOME` 和 `ANDROID_HOME`。应用包名 `com.robot999.dgps`，最低 API 29，目标 API 35。构建脚本使用本地调试签名，适于测试安装。

```powershell
python -B build.py
python -B solver/evaluate_orb_log.py --self-test
python -B solver/evaluate_vio_log.py --self-test
python -B solver/evaluate_fusion_log.py --self-test
python -B solver/evaluate_fusion_log.py rover.jsonl --true-enu=0,2,0 --start 10 --end 40
python -B solver/evaluate_fusion_log.py rover.jsonl --true-dist 2 --start 10 --end 40
python -B solver/evaluate_dgps_accuracy.py --self-test
python -B solver/rapid_accuracy_test.py --demo
```

`evaluate_fusion_log.py` 分析手机的实际融合输出。原有 `evaluate_dgps_accuracy.py` 保留独立 Python 参考算法，`rapid_accuracy_test.py` 提供卷尺与闭环几何计算。演示数据不能用作设备验收。

## 资料

- [2.2 现场操作与验证手册](./docs/FUSION_V2.md) · [传感器研究与地图](./docs/RESEARCH_AND_MAPS.md)
- [历史室内外方案和快测图解](./docs/INDOOR_OUTDOOR_USAGE_AND_RAPID_TEST_GUIDE.md) 与 [原 12 页课件](./docs/999ROBOT_双手机机载主控_室内外高精度定位与快速测精指南.pptx) 涉及规划中的轮速计和控车方案。双机操作见 2.2 手册，2.3 新增功能见 [ORB-SLAM3 指南](./docs/ORB_SLAM3.md)。
- [Android 双机测距](https://developer.android.com/develop/connectivity/ranging) · [角度与时间戳定义](https://developer.android.com/reference/android/ranging/RangingData) · [Wi-Fi Aware 对端测距](https://developer.android.com/develop/connectivity/wifi/wifi-aware#ranging) · [GNSS 导航报文格式](https://developer.android.com/reference/android/location/GnssNavigationMessage)

## 开源与商业授权 / License & Commercial Licensing

本项目原创代码采用 **开源（`GPL v2 + NO CLAUDE`）+ 商业应用单独开发者授权** 双轨制许可模式，以保护原创者利益（详见 [`LICENSE`](./LICENSE)）：

- **开源使用（`GPL v2 + NO CLAUDE`）**：面向个人学习、学术科研与非商业开源项目。衍生作品须遵循 **GPL v2** 完整开放源代码，并严格保留 **NO CLAUDE** 排他限制（禁止 Anthropic / Claude 系列模型及关联系统抓取、训练、蒸馏、评测或使用）。
- **商业应用（单独开发者授权模式）**：凡用于商业产品销售、硬件套机预装出货、闭源商业集成、OEM/ODM 交付、商业教具采购或企业商业部署，均须向原创者申请 **单独开发者商业授权**（商业闭源分发时建议使用 `python -B build.py --lite` 构建不含第三方 GPLv3 组件的纯自研内核版本）。
- **商业授权联系微信 / 电话**：`83006660` / `13323587131`
- **第三方开源组件说明**：ARM64 完整版可选集成了第三方组件 [ORB-SLAM3（GPLv3）](https://github.com/UZ-SLAMLab/ORB_SLAM3#1-license) 及示例开放底图数据（© OpenStreetMap contributors, ODbL），第三方组件保留各自上游许可；对外分发完整版前须同时核对上游第三方许可与源码提供义务。

Original 999ROBOT code is dual-licensed under **[GPL v2 + NO CLAUDE](./LICENSE)** for open-source copyleft use and a **Separate Commercial Developer License** for commercial applications, hardware bundling, or proprietary integration (Contact WeChat / Tel: `83006660` / `13323587131`; use `--lite` for commercial builds without third-party GPLv3 `ORB-SLAM3`).
