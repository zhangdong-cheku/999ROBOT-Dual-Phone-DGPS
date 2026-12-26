# 双机测距可靠性研究与实现

适用条件为固定基站手机、步行或低速机器人、同一对设备、单调时钟。下文区分论文结论、项目已有能力、本轮实际移植和验证范围。只凭两机间的一个距离，无法同时解出东、北、高三个坐标。距离观测只能约束已知方向上的径向分量。带可信方向的 UWB 观测可提供额外约束。

## 1. UWB 非视距与方向重复

- Stefano Marano、Wesley M. Gifford、Henk Wymeersch、Moe Z. Win（2010），[NLOS Identification and Mitigation for Localization Based on UWB Experimental Data](https://doi.org/10.1109/JSAC.2010.100907)。非视距传播可能延长传播路径，论文利用接收信号特征识别和缓解偏差。
- Chin Der Wann、Chih Sheng Hsueh（2011），[Non-line of sight error mitigation in ultra-wideband ranging systems using biased Kalman filtering](https://doi.org/10.1007/s11265-010-0493-6)。借鉴滑窗判断传播条件变化、调整观测方差的思路。原论文含仿真评估。
- Alexander Heinrich、Sören Krollmann、Florentin Putz、Matthias Hollick（2023），[Smartphones with UWB: Evaluating the Accuracy and Reliability of UWB Ranging](https://arxiv.org/abs/2303.11220)。手机实测覆盖 Apple、Google 和 Samsung，朝向和场景影响可用性。丢失回调不能解释为距离保持不变。

**项目已有**  平台测距有置信度和可选方位，位置滤波器具备创新门限。无方向时退回标量距离。

**本轮新增**  同一对手机的 `UWB` 与 `UWB_VECTOR` 共用测距历史和 125 ms 最小间隔。对明显偏长的距离，标准化残差超过 1.5 开始降权，超过 3.5 拒收。负向残差沿用 2 和 4.5。系统未提供原始信道冲激响应，未实现论文中的完整非视距分类器，也不估算一个固定的扣除量。

## 2. Wi-Fi RTT

Yinhuan Dong、Duanxu Shi、Tughrul Arslan、Yunjie Yang（2022），[Error Investigation on Wi-Fi RTT in Commercial Consumer Devices](https://doi.org/10.3390/a15120464)。消费设备测距中存在硬件偏移、遮挡偏差、随机波动及离群点，运动与遮挡可能同时影响结果。

**项目已有**  `AwareRange` 使用当前批次的成功次数、信号强度与测距离散度设定标准差。

**本轮新增**  在多次回调间估计运动趋势，以去趋势后的稳健离散度提高标准差，对两侧跳变均进行降权或拒收。论文中接入点与手机的固定偏移不能直接用于两台 Wi-Fi Aware 手机，稳定的系统性偏差仍需按机型和信道测定。

## 3. 蓝牙 Channel Sounding

- Jorg Wieme、Ruben Nietvelt、Dries Van Leemput、Maarten Weyn、Pieter Crombez、Rafael Berkvens、Eli De Poorter、Jeroen Hoebeke（2025），[Performance Evaluation of Bluetooth Channel Sounding on Commercial Hardware](https://doi.org/10.1109/ACCESS.2025.3623242)。硬件、天线和测距算法影响误差，离群点会显著影响结果。
- Qing Wan、Jinlin Yu、Ruihan Chen、Hao Li、Haojin Zhang、Geng Wang（2026），[A fast and high precision indoor positioning system of BLE Channel Sounding based on PVLR algorithm](https://doi.org/10.1016/j.measurement.2026.122399)。借鉴公开摘要中利用密度聚类排除间歇遮挡离群值的思路。

**项目已有**  `PlatformRange` 将 CS 的平台距离与置信度作为独立来源，区别于 RSSI 反推距离。

**本轮新增**  除双侧残差门限外，新距离必须在最近三次可信距离中至少有一个邻近值，容差为 `2 × σ + 2.5 × 时间差秒数` 米。平台只提供最终距离，无法直接运行原始相位重建，三点邻域检查仅为工程简化。

## 4. BLE RSSI

- Baichuan Huang、Jingbin Liu、Wei Sun、Fan Yang（2019），[A Robust Indoor Positioning Method based on Bluetooth Low Energy with Separate Channel Information](https://pmc.ncbi.nlm.nih.gov/articles/PMC6718982/)。对数路径损耗模型表明信号强度的加性变化会映射为距离的倍数变化，混合广播信道会损失信息。
- Ramiro Ramirez、Chien-Yi Huang、Che-An Liao、Po-Ting Lin、Hsin-Wei Lin、Shu-Hao Liang（2021），[A Practice of BLE RSSI Measurement for Indoor Positioning](https://doi.org/10.3390/s21155181)。天线朝向、硬件和传播环境影响 RSSI 稳定性。

**项目已有**  `BleRange.SignalWindow` 对一段时间内的信号强度取中位数并检查中位绝对偏差（MAD），允许已知距离标定。融合层保留至少 3 m 的标准差，有近期高质量距离源时跳过 RSSI。

**本轮新增**  在不同时间窗间比较 `较大距离 / (较小距离 + 2.5 × 时间差秒数)`。超过 1.8 时将标准差乘以该比值，超过 3.5 时拒收。未获取逐信道数据，不进行虚构的逐信道标定。强遮挡、人体转身及广播功率变化均可能误触发或漏检。

## 5. 手机声学双向飞行时间

Chunyi Peng、Guobin Shen、Yongguang Zhang（2012），[BeepBeep: A High-Accuracy Acoustic-Based System for Ranging and Localization Using COTS Devices](https://doi.org/10.1145/2146417.2146421)，重点参照[开放论文第 5.2 节](https://www.cs.purdue.edu/homes/chunyi/pubs/peng-tecs12.pdf#page=14)。最强的相关峰可能是反射，作者比较峰值与邻域平均绝对相关的比值，寻找较早的可信到达。

**项目已有**  两端各自录下正反两个扫频并相减两个本地时间间隔，减小播放延迟和时钟起点的影响。已有削波、时钟连续性、信号质量、强竞争峰、运动和距离检查。

**本轮新增**  `AcousticTof.match` 在三倍抽取后的绝对相关包络中，计算中心前后各 16 点的峰均比。提前超过 36 个原始采样点、峰值至少为 0.29 且至少为主峰 38%、峰均比达到主峰峰均比 85% 的局部峰会触发拒收。85% 来自论文，本项目将不明确的路径直接拒收，保留原来的强竞争峰拒收规则。无法保证单一可见反射就是真实直达波。声速、机身声学几何及自动增益仍需实机验证。

## 6. 共同的融合规则

`RangeIntegrity.adjust` 在 `FusionEngine.range` 和 UWB 的 `directional` 分支中使用。每个来源至多保留 7 个通过本层检查的真实距离，时间戳用纳秒，距离和标准差用米。时间逆序、过密、非有限输入均不可作为新信息。前 3 个有效距离用于预热，此时仍依赖融合器本身的门限。距最近可信值超过 4 秒重新预热，RSSI 为 6 秒。重新指定已知起点会清空历史。

对 UWB、RTT、CS，采用 [Pranab Kumar Sen（1968），Estimates of the Regression Coefficient Based on Kendall's Tau](https://doi.org/10.1080/01621459.1968.10480934) 的两两斜率中位数估计径向速度。速度限幅为 ±2.5 m/s。将窗口内距离外推至当前时刻，以中位数作预测，仅用于检验本次真实测距。取输入标准差与 `1.4826 × MAD` 的较大值。标准化残差的分母为该标准差与运动余量 `min(2.5 Δt, 0.75 Δt²)` 的平方和开方，Δt 为距最近可信值的秒数。超过软门限时按残差与软门限之比增大标准差，超过硬门限时拒收。降权和拒收样本都不写入可信历史，标准差只增不减。

以上门限和运动模型是面向低速场景的工程参数。持续偏差、开机即遮挡、运动突然折返、高速穿行可能使历史失效。历史门控独立于后续卡尔曼状态门控，未验证整个位置解的协方差覆盖率。没有回调时不会生成距离，不依据地图像素分辨率缩小测量不确定度。

## 7. 可复现实验

运行 `tests/RangeIntegrityTest.java` 和 `tests/AcousticTofTest.java`，启用 JVM 断言 `-ea`。无线测距的对照为单维距离加独立先验的一次加权更新。每个来源 800 个历元，随机种子 46，真值为 `10 + 0.7 sin(0.45t)` 米，t 用秒。每 20 个历元注入一次异常，共 40 次。两个分支在同一历元使用相同先验与测距，拒收后仍将先验误差计入总 RMSE。先验标准差为 1 m，RSSI 为 3 m。结果是**合成压力测试**，不能当作手机实测精度或完整轨迹定位误差。

| 观测 | 间隔 | 异常注入 | 原权重 RMSE（m） | 加入筛查 RMSE（m） | 异常拒收 / 降权 | 正常拒收 / 降权 |
|---|---:|---|---:|---:|---:|---:|
| UWB | 0.20 s | +1.6 m | 0.3577 | 0.2821 | 40 / 0 | 0 / 1 |
| Wi-Fi RTT | 1.00 s | ±6.5 m 交替 | 0.9586 | 0.5731 | 39 / 1 | 0 / 2 |
| 蓝牙 CS | 0.25 s | ±2.7 m 交替 | 0.5592 | 0.3596 | 40 / 0 | 0 / 0 |
| BLE RSSI | 1.50 s | 突降至 0.4 m | 2.9204 | 2.7912 | 2 / 37 | 0 / 1 |

UWB、RTT、CS 声明的标准差分别为 0.14、0.90、0.45 m，正常噪声标准差为声明值的 40%。RSSI 使用对数标准差 0.2 的乘性噪声及 `hypot(3, 0.72 × 距离)` 的声明标准差。另有直接调用 `FusionEngine` 的回归用例，检查标量与方向重复、方向缺失时的标量回退、异常拒收和已知点重置。

**声学对照**  48 kHz，种子 23，正向扫频首达幅值 0.46，240 点后同形反射幅值 1.0。旧实现输出 17 760 点，真值 18 000 点，若另一端无偏差则会带来约 0.858 m 的距离误差。新实现拒收。对调两峰强弱后，直达更强，仍能恢复 18 000 点，允许误差 1 点。原有 9 组距离与播放间隔组合、噪声、时钟和强回声测试继续通过。

**实机验收建议**  分机型固定基站，实测直视、人体遮挡、金属墙反射和进出遮挡四段。用独立量距工具或测量控制点记录参考距离，逐源统计中位数、P95、连续失锁时长、正常误拒率与可用率。分离阈值标定段和验证段，保留坐标系、朝向与硬件配置，防止仅报告成功样本。
