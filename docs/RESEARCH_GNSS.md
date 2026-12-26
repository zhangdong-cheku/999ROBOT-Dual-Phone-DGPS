# 手机 GNSS 观测可靠性与双机差分

本轮改动聚焦手机原始 GNSS 接收机的四类信号。两台设备须有同星同频观测。解算量为移动端相对基站的 ENU，原点和基站坐标误差会传给地图。以下实验均为仿真，无法给出某款手机的实测精度保证。

## 1. 伪距、载噪密度比 C/N₀、高度角

Yanjie Li, Changsheng Cai, Zhenyu Xu（2022），[A Combined Elevation Angle and C/N0 Weighting Method for GNSS PPP on Xiaomi MI8 Smartphones](https://doi.org/10.3390/s22072804)，Sensors 22(7), 2804。第 2、3 节分析手机天线导致的观测噪声、码多路径与 C/N₀、高度角之间的关系，并组合两类定权信息。手机、频点和安装条件都会影响关系。文中实验为小米 MI8 的 PPP，不能将其误差指标转作本项目双机双差性能。

原程序已有最低高度角 15°、最低 C/N₀ 22 dB-Hz、两机取较低 C/N₀、按高度角和频段给方差、同频选参考星及双差创新 Huber 降权。保留这些机制和模型常数。高载噪比仍可能来自强反射，尤其当这颗星成为参考星时，每个双差都会被污染。

## 2. 高信号强度下的异常伪距

Jong-Sung Lee, Kwan-Dong Park, Bong-Gyu Park, Miso Kim（2025），[Development of a Weighting Model Based on C/N0 and Code Pseudorange Residuals for Smartphone GNSS Positioning](https://doi.org/10.11003/JPNT.2025.14.1.11)，JPNT 14(1), 11–19。结合 C/N₀ 和伪距曲线拟合残差识别测量质量变化。其 Galaxy S21+ 数据与滑窗模型支持检查实际残差的思路，不能直接用于标定本项目的门限。

新增 `DgpsEngine.screenCode`。已有上轮状态且同频至少五星时，在选参考星前，对各星计算伪距单差与预测几何的残差 `r = SD_code + LOS · baseline_pred`。预测只外推 IMU 尚未覆盖的时间。用同频残差中位数去掉两机公共钟差，计算各星偏差绝对值 d。若 d 同时超过 4 倍模型标准差和 5 × 1.4826 × MAD，则将该星码方差增加 d²，并降低参考星优先级。MAD 为组内残差绝对偏差的中位数。保留可用载波，沿用载波可用性优先的选星顺序。这里采用当前历元多星横向比较，省去了论文的滑窗曲线拟合。

另外采集端跳过 Android 明确标记 `MULTIPATH_INDICATOR_DETECTED` 的观测。状态为 UNKNOWN 的信号继续经过解算器检验。首次初始化、同频观测不足、多颗星同时受污染或强机动时，残差检查可能漏检或误判。

## 3. 多普勒伪距率与载波连续性

Taro Suzuki（2023），[Precise Position Estimation Using Smartphone Raw GNSS Data Based on Two-Step Optimization](https://doi.org/10.3390/s23031205)，Sensors 23(3), 1205。第 5.2 节和式 (4) 检查多路径标记，将载波增量与两历元多普勒积分进行比较。在 GSDC 的 1 Hz 数据上使用 1 m 门限，论文采用两步因子图优化。本项目保留原有实时双差滤波。

- 原程序通过 Android ADR 状态位、半周标志、载波不确定度和双差创新检验判断相位连续性，用基站伪距率把基站观测对齐到移动端时刻。
- 新增 `SatObs.checkedRateMps` 与 `AndroidGnssCollector` 采集检查。仅允许绝对值小于 10000 m/s、报告的 1σ 在 (0, 0.5] m/s 的伪距率用于外推。按单星采样时间偏差传播其不确定度到码和载波。速率不可用且信号无需内部时间平移时，保留原始量并用 NaN 表示速率缺失。异步双机对齐会跳过缺失有效伪距率的基站信号。v1 二进制布局不变，未传输速率标准差，因而按准入上限 0.5 m/s 估计异步载波方差，替代原先的 0.03 m/s 假设。老版本发送端和导入数据可能未经过新的门限。
- 新增 `DgpsEngine.screenPhaseRate`。对基站和移动站分别按实际历元间隔计算 `ΔADR − Δt × (rate_prev + rate_now) / 2`，直接使用米和米每秒。每个频段有至少五个可比较值时去除公共中位数。超出 1 m、1 m/s × Δt 和 5 × 1.4826 × MAD 三者最大值的信号，本轮不进 TDCP 和载波偏差状态，下轮重新建弧。基站异常还会抬高异步码方差。重置、时钟断续或长间隔会清除历史。

[Android GnssMeasurement 接口](https://developer.android.com/reference/android/location/GnssMeasurement) 指定伪距率符号与原始多普勒频移相反，且未扣除接收机和卫星的钟频误差。文中的米制 ADR 与伪距率可直接相减。0.5 m/s、五颗星及 MAD 判据均为工程选值。对不提供合格不确定度的设备，异步差分可用率会下降，需按机型核查。

## 4. 时间差分载波相位 TDCP

Antonio Angrisano, Giovanni Cappello, Silvio Del Pizzo, Salvatore Gaglione（2022），[Time-Differenced Carrier Phase Technique for Precise Velocity Estimation on an Android Smartphone](https://doi.org/10.3390/s22218514)，Sensors 22(21), 8514。第 4、5 节在手机测速中考察几何、冗余观测和 RAIM。静态开阔场测试仍有异常值，不能推断所有周跳均能检出。

保留原有位移预测差 0.35 m 门限及几何检查。新增 TDCP 最小二乘拟合后的冗余残差检验。超过三行观测时，任一残差超过 8 cm 与 4.5 倍观测标准差两者的较大值，则本次不以 TDCP 更新速度。伪距与连续载波仍按各自规则更新。共享参考星的残差有相关性，当前未实施完整 RAIM 子集隔离、检验保护级或安全认证。少于四行时缺乏冗余，只有原有筛选。

## 5. 故障注入与代价

用相同的 `tests/GnssResearchTest.java` 输入分别运行改动前留存的 `DgpsEngine.java` 与本轮引擎。旧引擎仅作数值记录，新引擎使用 `-ea` 启用断言。星空为 8 颗模拟 GPS L5，基线真值 (2.3, −1.0, 0.2) m。两机的历元公共钟差分别变化，验证去公共量后不会整体误删。伪距用随机种子 777，单机噪声标准差 0.65 / sin(高度角) m，12 个干净历元后统计 20 个历元。载波故障组单独使用无噪声已标定静态基线，在第 9 个历元注入故障。

| 试验 | 原引擎 | 新引擎 |
|---|---:|---:|
| 纯伪距正常，水平 RMSE | 1.264 m | 1.264 m |
| 高 C/N₀ 参考星伪距持续 +35 m，水平 RMSE | 43.105 m | 1.417 m |
| 异步 35 ms，基站参考星速率 +7 m/s，当次水平误差 | 0.3079 m | <0.0001 m |
| 同上，TDCP 采用行数 | 7 | 6 |
| 参考星未标记相位跳变 +1.35 m，TDCP 采用行数 | 0 | 6 |
| 非参考星未标记相位跳变 +0.30 m，TDCP 采用行数 | 7 | 0 |

大幅改善对应刻意设置的单星参考星故障。小跳变案例验证速度更新被阻断，无法证明位置完全无偏。旧回归测试所有原门限保持不变，比较结果也显示保守降权有代价。

| 旧回归测试 | 原引擎 | 新引擎 |
|---|---:|---:|
| 已标定动态 117 点，水平 RMSE / P95 | 0.7 / 1.2 cm | 0.8 / 1.2 cm |
| 冷启动浮点 120 点，水平 RMSE / P95 | 25.1 / 36.6 cm | 25.1 / 37.5 cm |
| 多路径和周跳 87 点，水平 RMSE / P95 | 0.7 / 1.1 cm | 0.7 / 1.2 cm |
| 融合轨迹 880 点，水平 RMSE / P95 | 0.037 / 0.069 m | 0.038 / 0.069 m |

在项目根目录使用 JDK 17 复跑新引擎故障注入。采集端另外用 Android 36 SDK 编译，未连接真机。

```powershell
$testOut = Join-Path $env:TEMP 'robot999-gnss-test'
New-Item -ItemType Directory -Force $testOut | Out-Null
javac --release 8 -encoding UTF-8 -d $testOut -sourcepath app/src/main/java tests/GnssResearchTest.java
java -ea -cp $testOut com.robot999.dgps.GnssResearchTest
```

现场应分别收集开阔地、墙边和树荫下的同步双机原始数据，记录手机型号、频点、安装朝向、已知基线和独立测量真值。按同一历元比较定位有效率、水平 RMSE、实测 P95、错误高精度标记率与失锁重获时间。评估地图约束时应保留未经地图修正的原始融合结果。
