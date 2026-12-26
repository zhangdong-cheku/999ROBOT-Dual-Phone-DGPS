# ORB-SLAM3 后摄与 IMU 标定

第一次试跑可直接启动，无需放置文件。界面显示“估算参数”时，应用按 Camera2 的内参或焦距和裁切区域推算针孔模型，设残余畸变和相机至 IMU 的平移为零，按后摄安装角推算旋转。惯性模式使用 200 Hz 和一组通用噪声初值。镜头畸变、机身内的传感器间距、时延及实际采样率都可能带来漂移或初始化失败。**评估米制轨迹前，请用本机实测参数，并以独立实测距离复核。** 纯单目模式即使标定正确也没有绝对尺度。

## 准备标定文件

1. 按运行时的后摄、原始方向、YUV 输出分辨率和防抖、畸变校正状态采集标定数据。应用优先选择 640 × 480，实际尺寸取决于设备。不要直接套用相册照片、多摄切换后的参数或另一台同型号手机的数据。
2. 在电脑上将结果保存为 `orb-camera.properties`。文件使用 ASCII 键名和值、英文小数点和逗号，无 BOM，大小不超过 16 KiB。以下数值只示范格式，不能作为实测标定。纯视觉可省略从 `T_b_c1` 开始的整组参数。两个模式可以共用完整文件。

```properties
width=640
height=480
orientation=90
fx=509.0
fy=510.5
cx=319.0
cy=239.5
k1=-0.017
k2=0.01
p1=-0.000012
p2=0.000032
k3=0.0
T_b_c1=0,-1,0,0.032,-1,0,0,0.041,0,0,-1,-0.005,0,0,0,1
NoiseGyro=0.00112
NoiseAcc=0.021
GyroWalk=0.000059
AccWalk=0.0025
Frequency=195
```

3. 先运行一次 ORB-SLAM3 以创建外部应用专属目录，再停止跟踪。将文件复制到 `getExternalFilesDir(null)`。若已存在同名文件，请先备份。常见主用户路径可用以下命令写入。

```powershell
adb push orb-camera.properties /sdcard/Android/data/com.robot999.dgps/files/orb-camera.properties
```

4. 重新启动跟踪，观察“已读机型标定”提示。它表示文件通过了格式和数值检查，精度仍需实测。文件为空、含未知键、缺少当前模式所需的参数、分辨率或方向不符时，本次启动会停止。要恢复估算参数，先停止跟踪，再将手机上的文件改名并重启跟踪。

## 参数与坐标约定

| 属性 | 含义与单位 |
|---|---|
| `width`、`height`、`orientation` | 传入引擎的原始帧像素宽高及 [Camera2 SENSOR_ORIENTATION](https://developer.android.com/reference/android/hardware/camera2/CameraCharacteristics#SENSOR_ORIENTATION)，角度取 0、90、180 或 270。锁定竖屏不会旋转传入的 Y 图像。 |
| `fx`、`fy`、`cx`、`cy` | 针孔焦距及主点，单位为输出图像像素。有效主点在画面内。 |
| `k1`、`k2`、`p1`、`p2`、`k3` | OpenCV 径向和切向畸变模型。若只拟合四个参数，令 `k3=0`。若零残余畸变已经验证，五项全填零。上游用 `k1` 决定是否去畸变，故拒绝仅其他项非零的组合。 |
| `T_b_c1` | 从相机坐标到 Android 设备 IMU 坐标的齐次变换，按行展开 16 个数，最后一行为 0、0、0、1。平移以米计。 |
| `NoiseGyro`、`NoiseAcc` | 陀螺仪与加速度计的连续时间白噪声密度，单位分别为 (rad/s)/√Hz 与 (m/s²)/√Hz。 |
| `GyroWalk`、`AccWalk` | 两种传感器的零偏随机游走，单位分别为 (rad/s²)/√Hz 与 (m/s³)/√Hz。 |
| `Frequency` | 实测 IMU 采样频率，单位 Hz。用陀螺仪连续样本的时间间隔估算。Android 请求 5 ms 间隔，实际到达率可能不同。 |

后摄光学坐标的 X 向图像右、Y 向图像下、Z 指向场景。[Android 设备轴](https://developer.android.com/develop/sensors-and-location/sensors/sensors_overview#sensors-coords)按自然屏幕方向定义，X 向右、Y 向上、Z 指向屏幕外。若传感器安装角为 90°，后摄原图向右对应设备的 −Y，原图向下对应 −X，光轴对应 −Z。应用检查旋转正交性及其与该机安装方向的偏差，允许偏离名义旋转至多 15°，平移长度上限为 0.5 m。这些是防止轴向或单位错误的工程限值。

使用 [Kalibr](https://github.com/ethz-asl/kalibr/wiki/Yaml-formats) 时，若标定所用 IMU 轴与 Android 设备轴一致，需把 `T_cam_imu` 整体求逆。对旋转 R 和平移 t，逆变换为 R 的转置和 −Rᵀt。噪声参数参照 [IMU Noise Model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model)，使用连续时间值，由引擎按采样率离散化。当前实现用共享实时时钟并按有效行曝光中点对齐，未应用单独的 `timeshift_cam_imu`。若仍测到明显的时间偏差，需要先处理时序问题。

## 现场复核

选择有近远层次的静止纹理环境，缓慢横移并改变方向，避免只原地转动。等惯性初始化成功后，在两个已量取距离的固定点间往返，分开记录直线距离偏差、回到起点的误差和丢跟次数。更换相机、分辨率、裁切方式或系统更新改变相机处理流程时，应重新核对标定。读取了文件并不保证两台设备或不同镜头能复用参数。
