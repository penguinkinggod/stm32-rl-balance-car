# STM32 Two-Wheeled RL Self-Balancing & Line-Following Robot

> 基于 **STM32F103C8T6 + 全开源 3D 打印结构 + MuJoCo 强化学习（Sim2Real）** 的低成本二轮自平衡 & 黑线循迹小车。

![Status](https://img.shields.io/badge/Status-In%20Progress-blue)
![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B)
![CAD](https://img.shields.io/badge/CAD-OpenCASCADE%20%2F%20SolidWorks-orange)
![RL](https://img.shields.io/badge/RL-MuJoCo%20%2B%20PPO%20Sim2Real-green)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

---

## 1. 项目简介（Project Overview）

本项目是一个从零 DIY 的超低成本二轮自平衡机器人，目标很简单：**把结构公差、硬件接线、死区标定、PID 调参和 Sim2Real 仿真训练的坑全部踩完，让后来者集齐几十到百元级的常见淘宝散件，照着文档几小时就能无脑复刻、直接站起来跑！**

- **低成本保姆级复刻（Turnkey DIY）**：全套采用极易买到的常见散件（STM32F103C8T6 + TT 电机 + MPU6050 + 常见驱动板 + 14500 电池），提供零支撑 3D 打印文件、明确引脚表、开箱即用固件与训练好的 RL 权重，最大程度降低复刻门槛。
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
├── firmware/
│   └── 04_BalanceCar/  # STM32CubeMX + CMake HAL 固件（MPU6050 卡尔曼 + OLED 仪表盘 + TIM2 PWM + 串口交互）
├── rl_sim/          # MuJoCo 物理仿真 + PPO 训练与 C 权重导出脚本（规划中）
├── docs/            # 硬件实测记录、接线与调试档案
└── assets/          # 实物图与演示动图
```

---

## 3. 硬件清单（BOM）

| 模块 | 规格 / 型号 | 说明 |
| :--- | :--- | :--- |
| **主控板** | `STM32F103C8T6` 最小系统板 | 搭配 4 排彩针电源扩展板（板载 `6-30V -> 5V/3.3V` DC-DC 降压与电源开关） |
| **姿态传感器** | `MPU6050` / `MPU6500` 兼容款（6 轴 IMU） | 硬件 `I2C1` (400 kHz) 读取倾角（Pitch/Roll）与角速度（Gyro），板载卡尔曼滤波 |
| **屏幕（选配）** | `0.96 寸 4 针 OLED`（SSD1306） | 硬件 `I2C2` 实时显示姿态角、模式与 PWM 状态 |
| **电机驱动** | `L9110S_FOUR`（当前桌面联调） / `TB6612FNG`（备用升级） | 模块化 `motor.c` 封装，可按需无缝切换驱动板 |
| **动力电机** | 侧出轴无编码器直流减速 TT 电机 × 2 | `20 × 22 × 65 mm`，配 `65 × 25 mm` 车轮 |
| **寻路模块** | `5 路 TCRT5000` 红外循迹模块 | 安装于底壳车头调节槽，底面离地 `17.8 mm` 黄金检测高度 |
| **无线通信** | `JDY-33` 双模蓝牙模块（SPP3.0 + BLE4.2） | 手机遥控 + 无线调参 + 模式切换 |
| **供电系统** | 4 槽 5 号电池盒（2 节 `14500` 3.7V 锂电 + 2 个占位筒） | 输出 `7.4V` 稳压供电，顶置安装抬高倒立摆重心 |
| **结构件** | 3D 打印底壳 + 顶层电池托板 + M3 铜柱/螺丝 | PLA / PETG，填充 20%~25%，零支撑打印 |

---

## 4. 引脚分配（Pinout）

| 外设模块 | 接口 / 功能 | STM32 引脚 | 备注 |
| :--- | :--- | :--- | :--- |
| **MPU6050 / 6500** | `I2C1_SCL` / `I2C1_SDA` | `PB6` / `PB7` | 400 kHz，3.3V 供电 |
| **OLED（选配）** | `I2C2_SCL` / `I2C2_SDA` | `PB10` / `PB11` | 独立 I2C 不冲突 |
| **串口 / 蓝牙** | `USART1_TX` / `USART1_RX` | `PA9` / `PA10` | 115200 bps，支持中断交互指令（`M / S / B / IL / IR`） |
| **电机驱动（当前 L9110S）** | `TIM2 CH1~CH4` 4 路 PWM | `PA0` ~ `PA3` | 18 kHz PWM（`PA0/PA1` 左轮，`PA2/PA3` 右轮）；换用 `TB6612FNG` 时改 `PA0/PA1` + `PB12~PB15` |
| **黑线循迹** | 5 路数字输入 (`GPIO`) | `PA4` ~ `PA7`, `PB0` | 黑线=`0`，白底=`1` |
| **控制节拍** | 定时中断 (`TIM3`) | 内部定时器 | 5 ms（200 Hz） |

---

## 5. 3D 打印结构说明（Mechanical Design）

> [!WARNING]
> **v2.0 底壳试装已知问题（Known Issues — 暂不建议直接照单打印，近期将发布 `v2.1` 修复）**
> 1. **TT 电机槽偏紧**：目前实装需要轻微修薄/打磨电机外壳才能塞入（v2.1 将放宽槽位公差）；
> 2. **内侧壁干涉电机凸起**：TT 电机减速箱侧面有一个塑料防脱卡扣圆形凸起，会顶住 3.5 mm 内壁导致电机平面悬空，目前需手动削平凸起（v2.1 将在对应位置直接开避让孔）；
> 3. **内轴码盘干涉**：TT 电机内侧出轴自带的黑色 20 格光栅码盘会被底板卡住，目前需拔下码盘（v2.1 将增加码盘避让槽，方便后续选装测速）。
>
> 待全部电子件装车实测完毕后，会一次性汇总所有干涉点并更新 `v2.1` 单零件 STEP/STL。

- **底壳**（`hardware/step/balance_car_v2_base.step`，`114 × 92 × 29 mm`）：
  - 针对实测轮距电机壳仅 `3~4 mm` 的问题，采用**单内侧 3.5 mm 加厚壁 + 外侧全开放设计**，彻底杜绝蹭轮；
  - 装电机时将 `M3×30` 螺丝**从外往里穿**（薄螺丝头贴外侧），螺母拧在车内；
  - 预留 `46 × 73 mm` 拓展板调节腰孔与车头黑线循迹双跑道槽。
- **顶层电池托板**（`hardware/step/balance_car_v2_top_deck.step`，`72 × 88.8 × 13 mm`）：
  - 通过 4 根 `M3×35~45 mm` 铜柱架设于底壳上方，抬高重心减缓倒立摆倾倒角加速度；
  - 适配 `59 × 63 mm` 电池盒并前移 `4 mm` 自动配平 TT 电机尾部重量，四角自带沉头孔不顶电池盒。

---

## 6. 开发路线图（Roadmap）

- [x] **Phase 0（结构建模）**：实测全套 DIY 硬件尺寸，完成参数化 OpenCASCADE 3D 结构设计并导出单零件 STEP/STL，底壳已 3D 打印并完成电机试装
- [x] **Phase 1（底层外设联调）**：跑通 STM32 HAL 库 `I2C1` MPU6050/6500 卡尔曼姿态解算 + `I2C2` OLED 实时仪表盘 + `TIM3` 5ms 控制节拍 + `TIM2` 18 kHz PWM 电机驱动与串口交互指令（`M / S / B / IL / IR`）
- [ ] **Phase 2（PID 平衡站立）**：接入 7.4V 锂电，完成死区标定与串级 PID（直立环 + 历史 PWM 虚拟速度环）稳态站立
- [ ] **Phase 3（上层功能）**：接入 `JDY-33` 蓝牙遥控与 5 路红外黑线循迹寻路
- [ ] **Phase 4（Sim2Real RL）**：搭建 MuJoCo 物理仿真环境，使用 PPO + 域随机化训练策略并导出纯 C 权重部署到 STM32，实现 PID / RL 双引擎切换

---

## 7. 开源协议（License）

本项目采用 [MIT License](LICENSE) 开源，欢迎 Star、Fork 与交流改进。
