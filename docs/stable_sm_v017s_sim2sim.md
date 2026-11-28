# Roban StableSM v017S：第一版 sim2sim

来源 run：`1125_1448__R8-RobanS22-StableSM-v017S__BoxV15_Rollout78_FullDR_D14_WMPrev_ObsNoise2_FromScratch`。
本次固定 `model_35000.pt`，参考动作为 D1S2（`dance1_subject2.npz`）。服务器继续训练不影响本地版本。

## 启动

在本机桌面终端执行：

```bash
bash /home/thl/wt_wbc/lejulab_platform/scripts/run_stable_sm_sim2sim.sh
```

单环境 CPU MuJoCo，默认从仰躺的 default joint position 开始，以训练的标称 PD 保持关节；不会自动接入策略。自由相机，默认打开蓝色 Tracking 参考和关节 pos / vel / 实际 torque 曲线及限位表。

| 操作 | 按键 |
|---|---|
| 从当前物理状态接入策略，重置历史和 Tracking 时钟 | `P` / 手柄 `LB+X` |
| 退出策略，PD 目标切回默认关节角 | `H` |
| 全身零力矩软停 | `T` / 手柄 `LB+RB` |
| 重置为初始姿态，回到 PD 保持 | `R` |
| 暂停 / 继续仿真 | 空格 |
| 显示 / 隐藏 Tracking 参考 | `G` |
| 退出 | 关闭 MuJoCo 窗口 / 终端 `Ctrl+C` |

`H` 会移动关节回到 default position；零力矩软停用 `T`。手柄使用 `/dev/input/js0` 的 Linux Xbox 布局（X=2、LB=4、RB=5）；LB+RB 优先于接入策略。`--no-joystick` 禁用手柄。

```bash
# 改为默认站姿 / 俯卧初始姿态
bash /home/thl/wt_wbc/lejulab_platform/scripts/run_stable_sm_sim2sim.sh --initial-pose default
bash /home/thl/wt_wbc/lejulab_platform/scripts/run_stable_sm_sim2sim.sh --initial-pose prone

# 离线检查入口：无窗口，直接接入策略，运行 1000 个控制周期
bash /home/thl/wt_wbc/lejulab_platform/scripts/run_stable_sm_sim2sim.sh --headless --auto-start --steps 1000
```

没有训练 MDP 的提前 reset 或 20 秒 timeout。GUI 持续运行，手动 `R` 重置；D1S2 播完后保持末帧。

## 数据流

```text
CPU MuJoCo state
  -> Python bridge (joint names, base quaternion, base gyro)
  -> stdin pipe
  -> C++ StableSMPolicy (history + future reference + ONNXRuntimeModel)
  -> stdout pipe (raw action, target position)
  -> same C++ PD / effort clamp / overspeed gate
  -> direct joint torque -> CPU MuJoCo
```

这一步验证平台内的原生 C++ 策略模块。离线程序不链接 SDK、DDS 或硬件驱动，不发布机器人 topic。它不是既有 `launch_mujoco_sim_mimic_demo.sh` 的 DDS 整链路，也没有启动或修改机器人端服务。

代码位置：

- `src/leju-controllers/leju-rl-controller/src/rl/stable_sm_policy.cpp`：观测、参考窗口、ONNX 和 PD。
- `src/leju-controllers/leju-rl-controller/src/controllers/stable_sm_controller.cpp`：同一模块的 `ControllerBase` 生命周期接入，注册为 `StableSMController`。
- `src/leju-controllers/leju-rl-controller/tools/stable_sm_offline.cpp`：无 DDS 的本机仿真通信入口。
- `src/leju-mujoco-sim/python/leju_stable_sm/sim2sim.py`：MuJoCo 仿真及交互。
- `src/leju-controllers/leju-rl-controller/tests/test_stable_sm_parity.py`：数值核对。

新控制器随平台框架编译，但没有替换现有 controller_manager 配置和按键绑定。当前仅接受 `LEJU_STABLE_SM_SIM_ONLY=1`；输出 MuJoCo 专用 mode 3，绕过并联传动，不是实机执行器接口。后续接 DDS 整链路前还需替换平台默认 S17 仿真资产并核对 SDK 的 23 关节与策略 21 关节映射。本次离线 bridge 按名字使用训练模型的 21 个关节。

## 与训练对齐的接口

- 50 Hz 推理；物理步长 5 ms，200 Hz 更新 PD。
- 输入 `float32[1,1170]`；前 690 维为从旧到新排列的 10×69 本体历史。
- 单帧为 `[projected_gravity(3), base_gyro(3), q-q_default(21), dq-dq_default(21), previous_raw_action(21)]`。
- 后 480 维为 10 帧未来参考：先逐帧 `[q_ref,dq_ref]`（420 维），再逐帧相对旋转（60 维）。窗口步长 5 个控制周期，即覆盖 0–0.9 秒；末尾 clamp。
- 相对旋转为 `R_base.T @ R_ref` 前两列按行展开；quaternion 为 wxyz。
- 归一化已包含在 ONNX，不再重复处理。原始 action 不裁剪；目标为 `offset + scale * action`。
- 初次接入用当前本体观测填满历史，previous raw action 为零。
- Actor 始终输入 D1S2 Tracking 指令；不输入 Recovery 奖励参考、世界模型、Critic 或随机化参数。
- 模型使用训练的 Box v15 几何、质量、惯量、armature、求解器设置；PD、动作缩放、力矩和速度上限从 `actor.json` 读取。
- 默认全身（包括脚底）滑动摩擦为 0.8，地面为 0.3，不再由高摩擦地面盖掉全身低摩擦。其余摩擦分量沿用模型。
- 仿真执行显式 joint-space PD，再限幅并做超速同向力矩归零；MuJoCo 内置的 affine PD 已关闭，避免重复施加 PD。这与原训练的内置 PD 在积分时存在执行方式差别。
- 训练的 ObsNoise×2 和随机动作延迟不人为加到默认推理里。可微世界模型及其 previous-action 特权输入不属于部署 Actor。

## 本机产物与核对

本地模型、D1S2、训练配置和 MuJoCo 3.16.0 编译资产：

`/home/thl/wt_wbc/work/InstinctLab-local/runtime/recovery/roban_v017s_leju_sim2sim/bundle/`

依赖与核对输出：

`/home/thl/wt_wbc/work/InstinctLab-local/validation/recovery/20261125_v017s_leju_sim2sim/`

每次启动的配置、构建日志、曲线 CSV 和结果独立写入 `validation/recovery/<时间戳>_leju_stable_sm_sim2sim/`，不写入训练 run 或正式 TensorBoard。

已完成：

- PyTorch / ONNX CPU：20 组，最大 action 误差 `3.34e-6`。
- C++ / Python：60 组，观测及 action 最大误差均为 0；含任意朝向、历史重置/移动和末尾 clamp。
- 力矩上限、超速禁止同向出力和反向制动：4 组通过。
- 无窗口闭环 1000 步（20 秒）无 NaN；可见窗口、参考影子和关节曲线运行及正常退出通过。
- 平台 `rl_controller_framework` 以及主程序 `run_rl_controller` 编译链接通过。这些是接口检查，不代表起身成功率评估。

脚本沿用本机 Python 与已经安装在隔离目录中的 MuJoCo 3.16.0；不会改动系统环境。迁移机器时可设置 `LEJU_STABLE_SM_PYTHON`、`LEJU_STABLE_SM_BUNDLE`、`LEJU_STABLE_SM_BUILD`、`LEJU_STABLE_SM_MUJOCO_PYTHONPATH` 和 `EIGEN3_INCLUDE_DIR`；MJB 必须使用匹配的 MuJoCo 版本。
