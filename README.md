# STM32 Two-Wheeled RL Self-Balancing & Line-Following Robot

> 基于 **STM32F103C8T6 + 全开源 3D 打印结构 + MuJoCo 强化学习（Sim2Real）** 的低成本二轮自平衡 & 黑线循迹小车。

![Status](https://img.shields.io/badge/Status-In%20Progress-blue)
![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B)
![CAD](https://img.shields.io/badge/CAD-OpenCASCADE%20%2F%20SolidWorks-orange)
![RL](https://img.shields.io/badge/RL-MuJoCo%20%2B%20PPO%20Sim2Real-green)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

---

## 1. 项目简介（Project Overview）

本项目是一个从零 DIY 的超低成本二轮自平衡机器人，主打 **“极简硬件 + 全开源参数化 3D 结构 + PID / RL 双平衡引擎一键切换”**：

- **机械结构全开源**：使用 OpenCASCADE（Python 脚本）参数化生成双层 3D 打印车架（提供 `.step` 与 `.stl`），平放打印**零支撑**，外侧全开放防蹭轮设计，顶层电池托板自动前移配平重心。
- **双引擎平衡控制**：
  - 传统 **PID 平衡引擎**（含 TT 电机死区补偿 + 历史 PWM 虚拟速度估算）用于快速验证硬件闭环；
  - 进阶 **强化学习 RL 引擎**（MuJoCo 仿真 + PPO + 域随机化训练，导出轻量级纯 C 权重部署至 STM32 实时推理）。
- **上层拓展功能**：以全局平衡为底层背景板，叠加 **红外黑线循迹寻路** 与 **手机蓝牙遥控 / 在线调参**。

<!-- 后续把小车实物照 / 站立演示 GIF 放到 assets/ 目录后取消下面注释即可展示 -->
<!--
## 2. 实物与演示（Demo）
![Robot Photo](assets/robot_photo.jpg)
![Balancing Demo](assets/balance_demo.gif)
-->

---

## 2. 目录结构（Repository Structure）

```text
stm32-rl-balance-car/
├── hardware/
│   ├── step/        # 可编辑 B-Rep 单零件 STEP 模型（SolidWorks / Fusion360 / 拓竹切片直开）
│   ├── stl/         # 3D 打印高精度 STL 模型（平放零支撑）
│   └── scripts/     # OpenCASCADE 参数化建模 Python 脚本
├── firmware/        # STM32CubeIDE（HAL 库）嵌入式控制固件（开发中）
├── rl_sim/          # MuJoCo 物理仿真 + PPO 训练与 C 权重导出脚本（规划中）
├── docs/            # 硬件实测记录、接线与调试档案
└── assets/          # 实物图与演示动图
```

---

## 3. 硬件清单（BOM）

| 模块 | 规格 / 型号 | 说明 |
| :--- | :--- | :--- |
| **主控板** | `STM32F103C8T6` 最小系统板 | 搭配 4 排彩针电源扩展板（板载 `6-30V -> 5V/3.3V` DC-DC 降压与电源开关） |
| **姿态传感器** | `MPU6050`（6 轴 IMU） | 硬件 `I2C1` 读取倾角（Pitch）与角速度（Gyro） |
| **电机驱动** | `TB6612FNG` 双路直流驱动 | 驱动两颗 TT 电机，发热低、效率高 |
| **动力电机** | 侧出轴直流减速 TT 电机 × 2 | `20 × 22 × 65 mm`，配 `65 × 25 mm` 车轮 |
| **寻路模块** | 4 路 / 5 路红外循迹模块 | 安装于底壳车头调节槽，底面离地 `17.8 mm` 黄金检测高度 |
| **无线通信** | 蓝牙串口模块（`JDY-31` / `DX-BT24`） | 手机遥控 + 无线调参 + 模式切换 |
| **供电系统** | 4 槽 5 号电池盒（2 节 `14500` 3.7V 锂电 + 2 个占位筒） | 输出 `7.4V` 稳压供电，顶置安装抬高倒立摆重心 |
| **结构件** | 3D 打印底壳 + 顶层电池托板 + M3 铜柱/螺丝 | PLA / PETG，填充 20%~25%，零支撑打印 |

---

## 4. 引脚分配（Pinout）

| 外设模块 | 接口 / 功能 | STM32 引脚 | 备注 |
| :--- | :--- | :--- | :--- |
| **MPU6050** | `I2C1_SCL` / `I2C1_SDA` | `PB6` / `PB7` | 3.3V 供电 |
| **OLED（选配）** | `I2C2_SCL` / `I2C2_SDA` | `PB10` / `PB11` | 独立 I2C 不冲突 |
| **串口 / 蓝牙** | `USART1_TX` / `USART1_RX` | `PA9` / `PA10` | 115200 bps |
| **TB6612 PWM** | `PWMA` / `PWMB` (`TIM2`) | `PA0` / `PA1` | 10 kHz PWM |
| **TB6612 方向** | `AIN1` / `AIN2` / `BIN1` / `BIN2` | `PB12` / `PB13` / `PB14` / `PB15` | `STBY` 接 3.3V |
| **黑线循迹** | 4 路数字输入 (`GPIO`) | `PA4` ~ `PA7` | 低/高电平检测黑线 |
| **控制节拍** | 定时中断 (`TIM3`) | 内部定时器 | 5 ms（200 Hz）或 10 ms（100 Hz） |

---

## 5. 3D 打印结构说明（Mechanical Design）

- **底壳**（`hardware/step/balance_car_v2_base.step`，`114 × 92 × 29 mm`）：
  - 针对实测轮距电机壳仅 `3~4 mm` 的问题，采用**单内侧 3.5 mm 加厚壁 + 外侧全开放设计**，彻底杜绝蹭轮；
  - 装电机时将 `M3×30` 螺丝**从外往里穿**（薄螺丝头贴外侧），螺母拧在车内；
  - 预留 `46 × 73 mm` 拓展板调节腰孔与车头黑线循迹双跑道槽。
- **顶层电池托板**（`hardware/step/balance_car_v2_top_deck.step`，`72 × 88.8 × 13 mm`）：
  - 通过 4 根 `M3×35~45 mm` 铜柱架设于底壳上方，抬高重心减缓倒立摆倾倒角加速度；
  - 适配 `59 × 63 mm` 电池盒并前移 `4 mm` 自动配平 TT 电机尾部重量，四角自带沉头孔不顶电池盒。

---

## 6. 开发路线图（Roadmap）

- [x] 实测全套 DIY 硬件尺寸，完成参数化 OpenCASCADE 3D 结构设计并导出单零件 STEP/STL
- [ ] **Phase 1**：完成 3D 打印装车，打通 STM32 HAL 库 MPU6050 姿态解算与 TB6612 电机死区测试
- [ ] **Phase 2**：实现串级 PID（直立环 + 虚拟速度环）稳态站立
- [ ] **Phase 3**：接入蓝牙遥控与红外黑线循迹寻路
- [ ] **Phase 4**：搭建 MuJoCo 物理仿真环境，使用 PPO + 域随机化训练策略并导出纯 C 权重部署到 STM32，实现 PID / RL 双引擎切换

---

## 7. 开源协议（License）

本项目采用 [MIT License](LICENSE) 开源，欢迎 Star、Fork 与交流改进。
