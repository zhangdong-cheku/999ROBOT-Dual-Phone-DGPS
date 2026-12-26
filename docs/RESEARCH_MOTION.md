# 双机惯性、姿态与差压观测的可靠性

这三组改动在 `MotionSensors.java` 的采集入口生效。两台手机分别维护自己的 `MotionIntegrity.java` 状态，重新开始采集时清空。通过筛查的样本沿用原时间戳和原接口，交给 `FusionEngine.java` 或基站广播。下文区分论文结论、本项目选择的阈值和合成数据的结果。

## 1　加速度计、陀螺仪与零速更新

Isaac Skog、Peter Händel、John-Olof Nilsson、Jouni Rantakokko，2010，[Zero-Velocity Detection—An Algorithm Evaluation](https://doi.org/10.1109/TBME.2010.2060723)，IEEE Transactions on Biomedical Engineering 57(11)，2657–2666。

论文用足部惯导数据比较加速度移动方差、模长、角速度能量和联合检测。足部有周期性落地，轮式机器人可以长时间匀速滑行。这里借用联合能量统计量，不使用步态周期，也不把该论文的实验精度套用到车体。

- Android 优先提供去重力线加速度，缺失时沿用旋转向量、重力传感器或加速度低通估计重力的后备路径。只积分一路。陀螺仪样本超过 100 ms、质量不合格或缺失时，不判低振动。
- 保留单次硬阈值。线加速度模长超过 0.12 m/s² 或角速度超过 0.045 rad/s 时重置。中断超过 120 ms 后重新积累。
- `QuietWindow` 对最近 600 ms 的联合能量按时间求平均，低于 1 才允许报低振动。统计量为 `(|a|/0.08)² + (|ω|/0.022)²`，分母单位分别为 m/s²、rad/s。10 ms 内取最高能量，缓冲区固定。由于输入已去重力，未复现论文 SHOE 方法中对重力方向的估计。
- `FusionEngine.motion` 仍要求最近 1.3 s 内地速小于 0.08 m/s、地速标准差小于 0.22 m/s、估计水平速度小于 0.27 m/s 等条件才更新零速。缺少地速佐证时，静止手机也不会凭惯性观测触发零速。地速异常偏低或车体极慢运动时仍有误判风险。

## 2　磁力计、重力与手机姿态

Daniel Laidig、Thomas Seel，2023，[VQF: Highly Accurate IMU Orientation Estimation with Bias Estimation and Magnetic Disturbance Rejection](https://doi.org/10.1016/j.inffus.2022.10.014)，Information Fusion 91，187–204。[原文](https://arxiv.org/pdf/2203.17024)第 2.5 节和附录 F 给出磁场强度、倾角以及扰动恢复判据。

`MagneticGate` 移植这一组判据。姿态解算继续采用系统旋转向量，必要时用重力与磁场联合解算。未实现完整 VQF 的陀螺仪偏置估计、滤波及动态重建参考场。

- 由手机坐标系的向上单位向量和磁场计算向下为正的磁倾角，公式为 `−asin(dot(up, B)/|B|)`。重力向量不可用时可取旋转矩阵第 3 行。使用 [SensorManager](https://developer.android.com/reference/android/hardware/SensorManager) 坐标约定。
- 有位置参考时，用 [GeomagneticField](https://developer.android.com/reference/android/hardware/GeomagneticField) 的场强、倾角和磁偏角。场强从 nT 转成 µT。无参考时临时锁定首个稳定的局部场，后续获得地磁模型时按模型重新确认。只有磁北可用时，展示的方向会带磁偏角误差。
- 保留 18～80 µT 及系统精度至少为中等的要求。水平分量至少 8 µT，场强偏离参考不超过 10%，倾角偏离不超过 10°。任何一次不合格都中断，恢复需连续满足 0.5 s，间隔超过 250 ms 再次等待。磁观测已出现且被拒时，禁止直接从系统旋转向量恢复有方向的惯性积分和相机射线。仅提供旋转向量的机型保留独立后备通道。
- 保持模长和倾角不变的水平偏转仍可漏检。电机从开机就通电可能污染本地参考，磁极附近弱水平场也会损失可用率。关电机校验、远离磁性支架和用测量方位复核仍有必要。

## 3　两机气压计与高程

1. Kartik Muralidharan、Azeem Javed Khan、Archan Misra、Rajesh Krishna Balan、Sharad Agarwal，2014，[Barometric Phone Sensors – More Hype Than Hope!](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/hotmobile14b.pdf)，ACM HotMobile。手机间偏差和环境变化限制绝对气压测高，相对变化更有用。
2. Hao Xia、Xiaogang Wang、Yanyou Qiao、Jun Jian、Yuanfei Chang，2015，[Using Multiple Barometers to Detect the Floor Location of Smart Phones with Built-in Barometric Sensors for Indoor Positioning](https://doi.org/10.3390/s150407857)，Sensors 15(4)，7857–7877。论文研究多参考气压计辅助楼层识别。本系统只有一个固定站，只取共同环境变化补偿的思路，不推定楼层。
3. Mario Roos-Hoefgeest Toribio、Alejandro Garnung Menéndez、Sara Roos-Hoefgeest Toribio、Ignacio Álvarez García，2025，[A Novel Approach to Speed Up Hampel Filter for Outlier Detection](https://doi.org/10.3390/s25113319)，Sensors 25(11)，3319。采用文中介绍的经典中位数绝对偏差算法。窗口仅五点，直接计算 MAD，未用论文提出的加速近似。

两端各自用 `PressureGate` 筛查，再送入 `onPressure`。要求气压在 300～1100 hPa 开区间内，时间严格递增。包含当前样本的五点窗口预热后，计算中位数与 MAD。MAD 大于 0.12 hPa 或当前残差大于 `max(0.12, 3.5 × 1.4826 × MAD)` 时不发布。间隔超过 1.5 s 重新预热。通过时发送当前读数，避免把窗口中心的旧压力误标为最新观测。10 Hz 下通常需约 0.4 s 预热。连续三个一致的新值可以形成新的多数，既能跟随真实台阶，也意味着持续性偏压无法靠此方法消除。

既有融合器在已知点或足够可靠的双差高程处标定各机参考气压。移动站当前气压为 p，参考为 p₀，基站为 b 和 b₀。双端可用时，垂直位移近似为 `8434.5 × [ln(p₀/p) − ln(b₀/b)]` 米。基站气压过期时，单机相对测高使用更大的噪声。差压不更新水平锚点。两机不在相同气流环境、风扇直吹、空调压差、温漂或基站高度变化都可能引入持续误差。

## 4　可重复的合成对照

在项目根目录执行 `python build.py`。核心用例在 `tests/MotionIntegrityTest.java`，需启用 Java 断言。姿态时间戳、射线、旋转符号与过期检查沿用 `tests/MotionSensorsCheck.java`。

| 情景 | 旧逻辑 | 本次实现 | 统计量 |
| --- | ---: | ---: | --- |
| 50 Hz 慢转，线加速度模长约 0.06 m/s²、角速度 0.019 rad/s | 70/100 | 0/100 | 错报低振动的采样数 |
| 20 Hz，场强保持 50 µT，倾角从 40° 变为 65° | 20/20 | 0/20 | 受扰期间接纳的磁样本数 |
| 两机气压有四次脉冲 | 1.1115 m | 0.0387 m | 融合高度 RMSE |
| 相同轨迹，去掉四次脉冲 | 0.0231 m | 0.0261 m | 融合高度 RMSE |

前两行只比较判据，不能解读为位置误差或实际触发零速的次数。后两行都调用项目实际的 `FusionEngine`，两个版本只切换气压入口筛查。两端 10 Hz 采样，基站按 2 Hz 取当前值，叠加小幅正弦噪声，在第 1 s 标定 0.5 m 已知高度，统计随后 5 s 共 50 个估计。脉冲为基站两次 +0.44 hPa、移动站两次 −0.55 hPa。干净输入下预热改变了参考气压，RMSE 反而增加 0.0030 m。另测了缺失地速、陀螺仪缺报、姿态旋转、磁场恢复、乱序气压和连续高度变化。

这些定向样例验证异常处理逻辑，不能给出实机精度或普适阈值。实测应固定两机安装方向，分别记录电机开关、匀速、原地慢转、爬坡、风扇和长停数据。用独立控制点或测量轨迹统计各场景的误接纳率、误拒率、恢复时间、可用率及位置误差分位数，再调整阈值。
