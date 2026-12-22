# 999ROBOT-Dual-Phone-DGPS · 999ROBOT 双手机 GPS 差分高精度定位系统

[![999ROBOT Hub](https://img.shields.io/badge/999ROBOT-Project%20Hub-2563eb.svg)](https://github.com/zhangdong-cheku/999ROBOT)
[![Positioning](https://img.shields.io/badge/GNSS-Dual--Phone%20DGPS%20%2F%20Carrier--Phase-0f766e.svg)](#系统架构--architecture)
[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](./LICENSE)

**999ROBOT Dual-Phone DGPS** is a low-cost, hardware-free Differential GNSS (DGPS / Carrier-Phase RTK-lite) high-precision positioning system for **999ROBOT** outdoor mobile robots. Instead of requiring dedicated survey-grade RTK base stations, it pairs two Android smartphones supporting raw `GnssMeasurementsEvent` observations—one stationary phone acting as the **Base Station** and one robot-mounted phone acting as the **Rover**—to compute real-time double-differenced pseudorange, Doppler, and carrier-phase relative baselines for sub-meter to decimeter/centimeter-level outdoor robot navigation.

本项目是 **999ROBOT** 生态下的 **双手机 GPS / 多星座 GNSS 差分高精度定位项目**。通过两台支持 Android 原始卫星观测值（`GnssMeasurementsEvent`：伪距、多普勒与 L1/L5 双频载波相位）的普通智能手机——一台固定放置作为 **基准站（Base Station）**，另一台搭载于 999ROBOT 移动底盘上作为 **流动站（Rover）**——实时解算站间单差/双差基线向量与滤波位姿，无需昂贵的专用测绘 RTK 电台与基站硬件，即可为户外巡检、草坪作业与教学移动机器人提供高鲁棒的相对高精度定位。

---

## 核心特性 / Key Features

- **零专用测绘硬件成本（Zero Extra RTK Hardware）**：直接复用两台主流双频（L1 + L5 / B1I + B2a）Android 手机内置 GNSS 芯片的原始观测流。
- **双差伪距 + 载波相位平滑（Double-Differenced Pseudorange & Carrier-Phase Smoothing）**：消除公共电离层、对流层与卫星钟差/星历误差，结合多普勒测速与扩展卡尔曼滤波（EKF）抑制多路径跳变。
- **轻量实时无线链路（Low-Latency Differential Link）**：支持局域网 Wi-Fi UDP / 手机热点 / 蓝牙 / WebSocket 中继传输紧凑型原始观测帧。
- **999ROBOT 底盘直连集成（Direct 999ROBOT Chassis Integration）**：流动站手机解算出的东北天（ENU）相对高精度坐标与速度可直接通过 BLE / USB 串口下发至 999ROBOT 电机控制板闭环导航。

---

## 系统架构 / Architecture

```text
[ Base Phone · 基准站手机 ]                  [ Rover Phone · 车端流动站手机 ]
  Android Raw GNSS (L1/L5)                    Android Raw GNSS + IMU
  Pseudorange / Carrier / Doppler  ──────►    Time-Sync & Double-Difference EKF
        (Wi-Fi UDP / Hotspot / WS)                    │
                                                      ▼  ENU Baseline (x, y, z, v, heading)
                                            [ 999ROBOT ESP32 Motor Chassis ]
```

---

## 目录规划 / Planned Repository Layout

```text
999ROBOT-Dual-Phone-DGPS/
├── android-app/      # Base / Rover 一体化 Android 原始 GNSS 采集与实时差分解算 APP
├── solver/           # 双差伪距、Hatch 载波平滑与 EKF 基线解算核心及 Python 离线回放工具
├── protocol/         # 基准站-流动站紧凑观测帧协议与 999ROBOT 底盘位姿输出接口定义
├── datasets/         # 户外静态短基线与动态小车轨迹回放样例数据（RINEX / JSONL）
└── docs/             # 手机选型（L1/L5 原始载波相位支持列表）、天线放置与实地标定指南
```

---

## License

Released under the [MIT + NO CLAUDE License (MITNC-1.0)](./LICENSE).
