# STM32 Dual-Engine Balancing Car (PID + MuJoCo PPO Sim2Real)

> **AI-Agent-Ready** 的开源二轮自平衡小车：**STM32F103C8T6 + WHEELTEC R1 (MG310 双霍尔编码器)**，内置 **并联 PID 闭环（实测倾角锁定 `±0.5°`、位移 `< 1.5 mm`）** 与 **MuJoCo + PPO 强化学习 Sim2Real 纯 C 推理引擎**，蓝牙一条命令 `P` / `RL` 无缝切换！

![Status](https://img.shields.io/badge/PID-Verified_%C2%B10.5%C2%B0-brightgreen)
![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B)
![Motor](https://img.shields.io/badge/Motor-MG310%20Hall%20Encoder-orange)
![RL](https://img.shields.io/badge/RL-Sim_Verified_(Real_Test_WIP)-yellow)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

---

## ⚡ 交给你的 AI 一键部署（AI-Agent Quickstart）

把下面这段话直接复制给你的 AI 编程助手（Antigravity / Claude Code / Cursor / Codex），它就能照着仓库完成**编译 → 烧录 → 校验编码器 → 调参起飞**：

```text
请阅读本仓库的 README.md 和 docs/CAR_PROJECT.md，帮我完成 STM32F103C8T6 + WHEELTEC R1 (MG310) 平衡车的部署与调试：
1. 检查并编译 firmware/04_BalanceCar（CMake + ARM GCC），确认 0 错误。
2. 如果我已接好 ST-Link，请用 STM32_Programmer_CLI.exe (-c port=SWD mode=UR -w ...elf -v -rst) 帮我烧录。
3. 引导我通过 JDY-33 蓝牙（9600bps, ASCII + CRLF）依次完成：
   - 核对双路编码器 E:L,R 向前推均为正数（反了用 EL/ER）
   - 核对 M 250 两轮向前转（反了用 IL/IR）与倾角方向（IA）
   - 抓零点 Z0 并加载参考参数：KP 55, KD 1.8, KV 0.65, KI 0.08, YK 2.0, DZ 55 55 -> SAVE
4. 如果我要微调或重训强化学习策略，使用 rl_sim/env_balance_car_r1.py 与 train_ppo_r1.py，导出到 Core/Inc/rl_actor.h 后重新编译烧录。
```

---

## ✨ 核心亮点

- **双引擎实时切换（`P` / `RL`）**：
  - **并联 PID 引擎（✅ 已真机验收）**：200 Hz 直立 PD + 100 Hz 真实编码器速度/位置 PI + Z 轴陀螺仪 `YK` 防转环，参考 WHEELTEC MiniBalance 经典结构，实测桌面站立倾角锁定 **`±0.5°`**，500 ms 编码器波动仅 **`±9` 脉冲**（位移 `< 1.5 mm`）。
  - **MuJoCo PPO Sim2Real 引擎（🧪 仿真满步通过，真机待实测）**：`7 → 32 → 32 → 1` Tanh MLP，纯 C99 零依赖（仅占 ~5 KB Flash）。基于真实 MG310 参数 + **域随机化**（摩擦系数 `0.22` 光滑瓷砖 ~ `1.25` 鼠标垫、质量/重心偏移、`±1.5°` 零点误差、外力推搡、强平滑惩罚 `Δu²`）训练，评估 **1200/1200 满步 100% 存活**（真机上车效果待后续实测微调）。
- **开箱即用抗坑工程化**：
  - `I2C1` 总线 `BUSY` 死锁硬件自愈（9 个 SCL 脉冲 + 外设复位，彻底告别电机干扰卡死）；
  - Flash Page 63（`0x0800FC00`）掉电保存全部参数、电机/编码器极性；
  - 全部代码直接在 `Core/Src/` 完成外设配置，**无需重新打开 CubeMX 点引脚**。
- **纯蓝牙命令行调参**：不需要改代码重烧，网页串口（ASCII + CRLF）发一条指令即时生效。

---

## 📁 目录结构

```text
stm32-rl-balance-car/
├── firmware/
│   └── 04_BalanceCar/         # STM32F103C8T6 CMake HAL 完整固件
│       ├── Core/Inc/
│       │   ├── encoder.h      # TIM2/TIM3 4x 霍尔编码器驱动
│       │   ├── motor.h        # TIM1 1kHz PWM + TB6612FNG + 软死区
│       │   ├── balance_ctrl.h # 并联 PID / PPO RL 双引擎 + Flash 存参
│       │   └── rl_actor.h     # 自动导出的 PPO 纯 C 推理网络
│       └── Core/Src/          # encoder.c / motor.c / balance_ctrl.c / mpu6050.c / main.c
├── rl_sim/                    # MuJoCo + Stable-Baselines3 PPO 训练与导出
│   ├── balance_car_r1.xml     # WHEELTEC R1 MG310 真实尺寸物理模型
│   ├── env_balance_car_r1.py  # 真编码器 7D 观测 + 域随机化环境
│   ├── train_ppo_r1.py        # 8 核并行 PPO 训练脚本（45 万步）
│   ├── export_stm32_c.py      # PyTorch -> C99 头文件导出（含数值一致性校验）
│   └── models_r1/             # 训练好的 R1 best_model.zip
└── docs/
    └── CAR_PROJECT.md         # 完整踩坑演进记录、实测数据与调参笔记
```

---

## 🛒 硬件清单（BOM）

| 部件 | 规格 / 型号 | 说明 |
| :--- | :--- | :--- |
| **主控** | `STM32F103C8T6` 最小系统板 + 黑色扩展板 | 板载 `VIN 6-30V` 螺丝端子、5V/3.3V 稳压、Type-C 口 |
| **底盘 & 电机** | **WHEELTEC R1** 双层亚克力底盘 + 金属 U 型支架 + **2 × MG310** | `7.4V`, `1:20` 减速比, `400 RPM`, 霍尔编码器 `1040 脉冲/圈`, `48 mm` 橡胶轮 |
| **电机驱动** | `TB6612FNG` 模块 | `1 kHz` PWM，`VCC / STBY → 5V`，`VM → VIN+` |
| **姿态传感器** | `MPU6050` 模块（实测 `WHO_AM_I = 0x70` 兼容款） | 硬件 `I2C1` (200 kHz)，芯片朝上水平贴牢 |
| **无线通信** | `JDY-33` 双模蓝牙（`9600 bps`） | `USART1`，网页串口在线调参与遥控 |
| **电源 & 滤波** | `2 × 14500 3.7V` 锂电（带开关 2 节串联盒）+ `470µF / 16V` 高频电容 | 电容并接 `VIN+ / VIN-` 吸收电机启停尖峰 |
| **选配** | `0.96 寸 OLED`（I2C2）/ `5 路 TCRT5000` 巡线 | OLED 当前暂拆，不影响主控与蓝牙 |

---

## 🔌 引脚分配与 MG310 接线核对

| 模块 | 信号 / 引脚 | STM32 引脚 | 注意事项 |
| :--- | :--- | :--- | :--- |
| **左电机编码器 (`TIM2`)** | 白(3=A) / 黄(4=B) | `PA0` / `PA1` | 蓝(2) 接 **`3.3V`**，黑(5) 接 **`GND`** |
| **右电机编码器 (`TIM3`)** | 白(3=A) / 黄(4=B) | `PA6` / `PA7` | ⚠️ **PA0/1/6/7 不耐 5V，务必接 3.3V！** |
| **左/右电机 PWM (`TIM1`)** | `PWMA` / `PWMB` | `PA8` / `PA11` | `1 kHz` PWM |
| **电机方向 (`TB6612`)** | `AIN1/2` / `BIN1/2` | `PB12/13` / `PB14/15` | 红(6)=电机+，绿(1)=电机- |
| **MPU6050 (`I2C1`)** | `SCL` / `SDA` | `PB6` / `PB7` | `200 kHz`，`3.3V` 供电 |
| **JDY-33 蓝牙 (`USART1`)** | `TX` / `RX` | `PA10` / `PA9` | `9600 bps`（交叉接线） |
| **控制中断 (`TIM4`)** | 内部定时器 | — | `5 ms`（200 Hz） |

---

## 🎮 蓝牙串口指令速查（`9600 bps`, ASCII + CRLF, 每次一条）

| 指令 | 作用 |
| :--- | :--- |
| `S` / `P` / `RL` | 停机 / 切并联 PID / 切 MuJoCo PPO 强化学习 |
| `SAVE` / `I` | 保存当前全部参数与极性至 Flash / 查看当前参数 |
| `M <L> [R]` | 手动开环测试电机 PWM（如 `M 250`），范围 `-1000..1000` |
| `IL` / `IR` / `IA` | 一键翻转 左电机 / 右电机 / 倾角轴 极性 |
| `EL` / `ER` | 一键翻转 左编码器 / 右编码器 计数方向 |
| `Z0` / `Z <deg>` | 捕获当前角度为零点 / 手动设定机械平衡角 |
| `KP/KD/KV/KI/YK/DZ` | 在线修改 直立P / 直立D / 速度P / 位置I / 防转 / 死区 |
| `F` / `B` / `L` / `R` / `X` | 前进 / 后退 / 左转 / 右转 / 原地悬停 |

**实测黄金参数（WHEELTEC R1 桌面纹丝不动）：**
```text
Z=5.20  KP=55.00  KD=1.80  KV=0.65  KI=0.08  YK=2.00  DZ=55,55
```

---

## 🧠 自己重训 RL 策略（可选）

```bash
cd rl_sim
pip install -r requirements.txt
python train_ppo_r1.py                       # 8 核并行训练 45 万步（~4.5 min）
python export_stm32_c.py --model models_r1/best_model.zip
# 重新编译烧录 firmware/04_BalanceCar 后，蓝牙发 RL 即可对比 PID！
```

---

## 🧯 高频踩坑记录（省你两小时）

1. **ST-Link 闪一下就灭 / `No STM32 target found`**：先用万用表量主板 `3.3V` 电压！若被拉低至 `~0.8V`，多半是某个外设（如 OLED）`VCC/GND` 插反了，逐个拔插即可抓出凶手。
2. **一开速度环就往一边溜或狂冲**：盯住串口每 0.5 秒打印的 `E:左,右`——检查是否有某一路掉线变 `0`（如 `E:56,0`），以及 `M 250` 向前转时两路是否**均为正数**。
3. **烧录建议**：VS Code OpenOCD 偶发 `Error erasing flash` 时，直接使用 `STM32_Programmer_CLI.exe -c port=SWD mode=UR -w build/Debug/04_BalanceCar.elf -v -rst` 3 秒稳烧。

---

## 📜 开源协议

[MIT License](LICENSE) — 觉得这套 **AI-Agent-Ready** 的双引擎平衡车对你有帮助，欢迎点个 **Star** ⭐ 交流改进！
