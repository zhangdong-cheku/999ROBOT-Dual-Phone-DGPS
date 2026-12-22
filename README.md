# 999ROBOT-Dual-Phone-DGPS · 999ROBOT 双手机 GPS/GNSS 差分高精度定位系统

[![999ROBOT Hub](https://img.shields.io/badge/999ROBOT-Project%20Hub-2563eb.svg)](https://github.com/zhangdong-cheku/999ROBOT)
[![Android](https://img.shields.io/badge/Platform-Android%2010%2B%20(API%2029--35)-0f766e.svg)](#一机三模手机使用流程)
[![Positioning](https://img.shields.io/badge/GNSS-L1%2FL5%20Double--Diff%20%2B%20TDCP%20%2B%20ESKF-7c3aed.svg)](#核心算法与精度判定体系)
[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](./LICENSE)

**999ROBOT Dual-Phone DGPS** (`com.robot999.dgps`) is a standalone **Android 10+ (`API 29 ~ 35`)** dual-smartphone Differential GNSS (Double-Differenced Carrier-Phase + TDCP + IMU ESKF) high-precision positioning studio and real-time accuracy judgment engine built for **999ROBOT** outdoor mobile robots. Two ordinary Android 10+ smartphones install the **same ~57 KB single APK**—one placed at the yard origin as **Base Station**, one mounted on the 999ROBOT 1.5 m mast as **Rover**—streaming raw `GnssMeasurementsEvent` L1/L5 + B1I/B2a observations over zero-server Wi-Fi Hotspot UDP (`< 1.1 KB/s` at `1 Hz`).

本项目面向 **Android 10 及以上（`API 29 ~ 35`）** 智能手机，无需采购千元级专用测绘 RTK 基站硬件，两部安卓手机安装**同一个超轻量 APK（约 `62 KB`）**，一台切换为 **基准站 / 室内监控台（Base）** 固定放置，另一台切换为 **机载主控大脑（Rover）** 搭载于 999ROBOT 的 1.5 米立柱顶端，通过手机热点 Wi-Fi UDP 零流量直连，实时完成双频（`GPS L1/L5`、`北斗 B1I/B1C/B2a`、`Galileo E1/E5a`）星间-站间双差载波相位、历元间载波差分（TDCP）、50 Hz 手机 IMU 融合解算与**六维实时精度评判 + 3 分钟零仪器快速测精**。

### 图文使用手册与 12 页 PPT 演示文稿
- **16:9 图文并茂 PPT 课件**：[`docs/999ROBOT_双手机机载主控_室内外高精度定位与快速测精指南.pptx`](./docs/999ROBOT_双手机机载主控_室内外高精度定位与快速测精指南.pptx)（12 页高清架构图、室内外详细用法、测试矩阵与 3 分钟快速测精法）
- **在线图文使用与快速测精手册**：[`docs/INDOOR_OUTDOOR_USAGE_AND_RAPID_TEST_GUIDE.md`](./docs/INDOOR_OUTDOOR_USAGE_AND_RAPID_TEST_GUIDE.md)
- **3 分钟 O-A-B 免罗盘快速精度评定脚本**：`python -B solver/rapid_accuracy_test.py --demo`

---

## 一、Android 10+ 软件基础架构

```text
999ROBOT-Dual-Phone-DGPS/
├── app/src/main/
│   ├── AndroidManifest.xml                  # Android 10+ (minSdk=29, targetSdk=35), location 前台服务与多播锁声明
│   ├── java/com/robot999/dgps/
│   │   ├── RawGnssTypes.java                # 原始伪距/载波(ADR)/多普勒、双频信号分级与五级精度判定模型
│   │   ├── BroadcastEphemeris.java          # GPS L1CA / 北斗开普勒广播星历解码、地球自转 Sagnac 修正与 ECEF⇄ENU 投影
│   │   ├── DgpsFrameCodec.java              # 零分片单 MTU 二进制 UDP 差分帧编解码 (<=1408B, CRC32 校验) + JSONL 日志
│   │   ├── DgpsEngine.java                  # 多普勒毫秒级异步时间同步 + 双频双差载波/伪距 + TDCP + 雅可比跨协方差 ESKF
│   │   ├── PrecisionJudge.java              # 六维实时精度判定器 (R95/CEP50/V95/误差椭圆/σ0卡方膨胀/RDOP/卷尺真值核验)
│   │   ├── AndroidGnssCollector.java        # Android 10+ GnssMeasurementsEvent (API 31+ FullTracking)、GnssStatus 与 50Hz IMU
│   │   ├── UdpDiffLink.java                 # 免服务器 Wi-Fi 热点 / 局域网 UDP 19990 广播与点对点差分收发器
│   │   ├── DgpsForegroundService.java       # Android 10~15 合规前台定位服务 + Partial WakeLock 防芯片省电占空比断流
│   │   ├── RadarPlotView.java               # 2D 东北天 (ENU) 实时轨迹与 95% 置信误差椭圆雷达图
│   │   └── MainActivity.java                # 单屏三合一工程界面：[1. 硬件体检] / [2. 基准站 Base] / [3. 流动站 Rover]
├── tests/
│   └── DgpsEngineAccuracyTest.java          # 构建期强制执行的 Java 轨道物理仿真与 4 场景精度门禁测试
├── solver/
│   └── evaluate_dgps_accuracy.py            # Python 离线实测 .jsonl 日志回放与 20×80 历元蒙特卡洛精度评测工具
├── build.py / build.cmd                     # 零 Gradle 纯本地 JDK17 + Android SDK 一键测试、编译、签名与校验脚本
└── LICENSE                                  # MIT + NO CLAUDE License (MITNC-1.0)
```

### Android 10+ 关键系统适配要点
1. **强制关闭芯片省电占空比（Continuous Carrier Phase）**：
   - `Android 12+ (API 31+)` 自动启用 `GnssMeasurementRequest.Builder().setFullTracking(true)`；
   - `Android 10 ~ 11 (API 29 ~ 30)` 兼容 `Handler` 回调并在 `[1. 硬件体检]` 页提供一键跳转系统「开发者选项 → **强制进行全面 GNSS 测量**」引导；
   - 配合 `FOREGROUND_SERVICE_TYPE_LOCATION` 前台常驻服务与 `PARTIAL_WAKE_LOCK`，防止基准站手机静置息屏时载波周跳。
2. **连续时钟锚定（防 `FullBiasNanos` 跳变）**：按 `HardwareClockDiscontinuityCount` 锁死首历元 `FullBiasNanos_0`，后续历元纯靠硬件连续计数器 `TimeNanos` 递推并统一对齐北斗 `14 s` 闰秒至 GPST。
3. **异步双手机多普勒毫秒级时间对齐**：两台手机独立采样存在 `10 ~ 80 ms` 异步偏差 $\Delta t$，利用多普勒距离变化率 $\tilde{\Phi}_b(t_r) = \Phi_b(t_b) + \dot{\rho}_b \cdot \Delta t$ 对齐至同一时刻（$|\Delta t| \le 50\text{ ms}$ 时外推残差 `< 1.5 mm`）。

---

## 二、如何判断定位精度？（实时自评判 + 实地真值核验）

在没有万元级激光跟踪仪或测绘 RTK 真值基准的现场，本软件通过 **「实时内部统计自评判」+「实地物理真值闭环核验」** 双重机制科学判定定位精度（详见 `PrecisionJudge.java`）：

### 1. 手机端实时六维精度自评判指标
- **水平 95% 置信半径 `R95`（2DRMS）与中位误差 `CEP50`**：对东北方向 $2 \times 2$ 后验协方差矩阵做精确特征值分解，实时给出误差椭圆长半轴 $a_{95}$、短半轴 $b_{95}$ 与方位角，并在雷达图上按比例实时绘制 **95% 误差椭圆**。
- **验后单位权方差因子 $\hat{\sigma}_0 = \sqrt{\mathbf{v}^T R^{-1} \mathbf{v} / \text{dof}}$ 动态膨胀保护**：当树荫、墙面反射导致伪距/载波残差增大时，自动按 $\max(1, \hat{\sigma}_0)$ 放大输出误差半径，**绝不虚报乐观精度**。
- **双差相对几何精度因子（`HDOP` / `VDOP` / `RDOP`）**、**共视双频连续载波锁星数**、**差分龄期（Age of Diff）** 与 **滚动窗口静态抖动 RMS**。

### 2. 五级精度自动分级标准（`PrecisionGrade`）

| 等级 | 界面状态徽章 | 判定门限（需同时满足） | 适用机器人任务 |
|---|---|---|---|
| **Level 5** | `厘米级高精解 (CM)` | `R95 <= 12 cm`、连续载波共视 $\ge 5$、已完成原点标定或整周比值检验 $\ge 3.0$、$\hat{\sigma}_0 \le 2.2$ | 充电桩精准返航对接、窄道循迹、精细割草/巡检 |
| **Level 4** | `分米级载波解 (DM)` | `R95 <= 35 cm`、连续载波共视 $\ge 4$、$\hat{\sigma}_0 \le 2.8$ | 园区/庭院自主航点导航、路径重访 |
| **Level 3** | `亚米级平滑解 (Sub-m)` | `R95 <= 90 cm`、连续载波共视 $\ge 3$ | 开阔草坪粗导航、冷启动收敛阶段 |
| **Level 2** | `米级伪距差分 (DGPS)` | `R95 <= 250 cm`、共视信号 $\ge 4$ | 单频旧手机或断续遮挡降级导航 |
| **Level 1** | `粗略/收敛中 (Coarse)` | 共视 `< 4` 或 `R95 > 2.5 m` 或 `HDOP > 8.0` | 暂停自动导航，提示等待搜星或移出遮挡 |

### 3. 零仪器实地真值核验方法（App 内置 `[标尺精度核验]` 按钮）
1. **卷尺静态/推移真值法**：先将流动站紧靠基准站已知起点（如正北 `0.500 m`）点一次 **`[原点3s标定]`**，随后沿地面卷尺推至 `2.000 m`（或 `5.000 m`、`10.000 m`）刻度处，点击 **`[标尺精度核验]`** 输入 `2.000`，App 立即统计滚动窗口输出**实测均值、绝对偏差（Bias）、RMSE、P50、P95 与静态抖动**。
2. **闭环归零误差检验法（Loop-Closure Test）**：小车从起点 `(0, 0)` 出发在庭院行驶任意大圈后精确停回起点标记处，点击 **`[标尺精度核验]`** 输入 `0.000`，直接检验全程累积漂移与归零残差。

---

## 三、算法仿真与蒙特卡洛精度评测结果

每次执行 `python -B build.py` 与 `python solver/evaluate_dgps_accuracy.py --self-test` 均会自动运行包含 **11 颗 GPS+北斗双频运动卫星、35 ms 双机采样异步偏差、非整周手机硬件相位偏置、L1/L5 码多路径噪声及周跳冲击** 的定量基准测试：

| 测试场景 | 2D-RMSE | CEP50 (中位) | R95 (95%分位) | 3D / 高程误差 | 精度等级判定 |
|---|---|---|---|---|---|
| **Baseline 1 · 单手机无差分伪距单点定位 (SPP)** | `201.7 cm` | `182.1 cm` | `332.6 cm` | `3D: 2510.0 cm` | `Level 1 · 粗略单点` |
| **Baseline 2 · 双手机单历元纯伪距差分 (无载波)** | `205.9 cm` | `167.1 cm` | `349.5 cm` | `3D: 575.3 cm` | `Level 2 · 米级伪距差分` |
| **Scenario B · 双频 L1+L5 无标定冷启动浮点载波 + TDCP** | **`25.1 cm`** | **`22.5 cm`** | **`36.6 cm`** | `3D: 51.3 cm` | **`Level 3/4 · 分米~亚米级`** |
| **Scenario A · 双频 L1+L5 + 999ROBOT 原点 3s 标定 (50m×25m 8字运动)** | **`0.8 cm`** | **`0.7 cm`** | **`1.2 cm`** | `3D: 1.9 cm` | **`Level 5 · 厘米级高精解`** |
| **Scenario C · 庭院 12.5 m 墙面多路径反射 + 3 星并发周跳冲击** | **`0.7 cm`** | **`0.6 cm`** | **`1.2 cm`** | `3D: 1.8 cm` | **`Level 5 · 厘米级高精解`** |
| **Scenario D2 · 原点标定后推至 `2.000 m` 卷尺刻度真值核验** | **`1.3 cm`** | **`0.6 cm`** | **`2.7 cm`** | `偏差: +0.6 cm` | **`Level 5 · 厘米级高精解`** |
| **Monte-Carlo (20组×80历元=1200样本) · 冷启动载波平滑** | **`33.3 cm`** | **`25.7 cm`** | **`57.6 cm`** | `高程: 65.0 cm` | **`Level 3 · 亚米级平滑解`** |
| **Monte-Carlo (20组×80历元=1200样本) · 原点 3s 标定双频载波** | **`2.5 cm`** | **`2.1 cm`** | **`4.4 cm`** | `高程: 5.2 cm` | **`Level 5 · 厘米级高精解`** |

> **真实户外手机天线边界说明**：实车户外受手机内置线极化 PIFA 天线相位中心抖动（PCV）与地面微多路径影响，建议在车端 `1.5 m` 立柱顶部手机下方垫一片 **`Ø12 ~ 15 cm` 圆形铝板/覆铜板（简易金属接地板）**。在该配置下，开阔天空配合原点 3 秒标定的实测预期水平精度（R95）约为 **`3 ~ 15 cm`**，树荫/建筑半遮挡庭院约为 **`15 ~ 40 cm`**。

---

## 四、一机三模手机使用流程

1. 将编译生成的 `dist/DualPhoneDgps-1.0.0.apk` 安装到两台 **Android 10+** 手机上。
2. 先在两台手机打开顶部 **`[1. 硬件体检]`** 标签页并点启动，确认显示 **双频 L5/B2a > 0 且连续载波 ADR >= 4**（若周跳频繁，点按钮跳入系统「开发者选项」开启 **强制进行全面 GNSS 测量**）。
3. **手机 A（基准站）**：开启个人 Wi-Fi 热点，固定在户外开阔原点支架上，切到 **`[2. 基准站 Base]`** 保持运行。
4. **手机 B（车端流动站）**：连接手机 A 的 Wi-Fi 热点，固定在 999ROBOT 立柱顶端，切到 **`[3. 流动站 Rover]`** 启动；发车前点击 **`[原点3s标定]`** 输入初始相对偏移（如 `0,0.50,0` 米），3 秒变绿（`厘米级高精解`）后即可发车并用 **`[标尺精度核验]`** 实地检验精度。

---

## 五、独立构建与离线精度回放

需要 Windows + Python 3.10+ + JDK 17 + Android SDK（支持环境变量 `JAVA_HOME`、`ANDROID_HOME` 或本机工具链）：

```powershell
# 1. 运行 Java 4 场景精度门禁单测并一键编译签名生成 dist/DualPhoneDgps-1.0.0.apk
python -B build.py

# 2. 运行 Python 20 轮蒙特卡洛统计精度评测（或回放手机实测录制的 dgps_*.jsonl 日志）
python -B solver/evaluate_dgps_accuracy.py --self-test
python -B solver/evaluate_dgps_accuracy.py dgps_1734880000.jsonl --true-dist 2.000
```

## License

Released under the [MIT + NO CLAUDE License (MITNC-1.0)](./LICENSE).
