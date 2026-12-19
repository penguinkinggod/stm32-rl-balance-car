# STM32 二轮平衡车 · MuJoCo + PPO Sim2Real 仿真训练

按实测 3D 打印底壳与 TT 电机参数搭建的 MuJoCo 3D 物理场景，采用 **100% 无编码器 6 维观测空间**（与 STM32F103C8T6 真机完全一致），支持导出纯 C 神经网络权重 `04_BalanceCar/Core/Inc/rl_actor.h`（仅 ~5.2 KB Flash，单次推理 < 0.6 ms）。

## 快速命令（在 `rl_sim` 目录下运行）

### 1. 打开 3D 实时窗口看小车平衡（无需训练，立刻可玩！）
```powershell
.\.venv\Scripts\python.exe eval_viewer.py --mode pd
```
> 3D 窗口操作技巧：**按住 `Ctrl + 鼠标右键` 拖动小车即可用手戳推它**，看它自己救回来！`Backspace` 复位，`Space` 暂停。

### 2. 训练 PPO 强化学习策略（含 Sim2Real 领域随机化）
```powershell
.\.venv\Scripts\python.exe train_ppo.py --steps 400000 --envs 8
```
*(CPU 上约 2~4 分钟即可收敛到 1500/1500 满分稳立！)*

### 3. 在 3D 窗口里看训好的 PPO 神经网络效果
```powershell
# 全自动秀：原地稳停 -> 丝滑前进 -> 刹车停稳 -> 丝滑倒车
.\.venv\Scripts\python.exe eval_viewer.py --mode ppo

# 一直丝滑往前巡航（+0.25 m/s）
.\.venv\Scripts\python.exe eval_viewer.py --mode ppo --vel 0.25

# 纯原地钉死悬停（0.0 m/s）
.\.venv\Scripts\python.exe eval_viewer.py --mode ppo --vel 0.0
```

### 4. 一键导出纯 C 神经网络到 STM32 工程
```powershell
.\.venv\Scripts\python.exe export_stm32_c.py
```
导出路径：`../04_BalanceCar/Core/Inc/rl_actor.h`，导出时自动校验 PyTorch 与纯 C 前向推理误差 `< 1e-5`。
