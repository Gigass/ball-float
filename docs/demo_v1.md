# 简化 Demo 使用说明

## 1. 目录
- `matlab/maglev_init.m`：集中参数（质量、磁力常数、参考间隙、PID、电流限幅等）。
- `matlab/maglev_build_model.m`：根据参数生成最小的 Simulink 模型 `maglev_simple.slx`。
- `matlab/maglev_run.m`：调用 `maglev_build_model` 并启动仿真，输出位置曲线。

- 默认情况下不启用扰动；若需要验证鲁棒性，可配合 `maglev_run_disturbance.m` 运行对比示例。

## 2. 快速上手
```matlab
cd matlab
simOut = maglev_run; % 自动生成 maglev_simple.slx 并仿真
```
脚本会弹出一张位置曲线，并在工作区生成 `y_log`。如需手动查看 Simulink 模型，可运行 `open_system('maglev_simple')`。

## 3. 调参
- 修改 `maglev_init.m` 中的 `pid`（默认 `Kp=18, Ki=220, Kd=0.6`）、阻尼 `damp` 或其他参数，再次运行 `maglev_run` 即可。
- 若需要手动调 PID，可在 Simulink 模型的 PID 块里勾选“自动调参”进行实验。
- 只保留一个限幅（电流），因此响应对 PID 非常敏感，当前默认值已能在 5 s 内平稳收敛，如需更快响应可逐步增加 `Kp/Ki` 或减小 `damp`。

## 4. 可选扩展
- 如需验证扰动，可启用 `maglev_init.m` 中的 `dist.enable=1`，或直接运行 `maglev_run_disturbance`，脚本会分别展示无扰动与扰动响应曲线。
- 如果想重新启用脚本化扫参，可在后续迭代中重新引入 `maglev_sweep.m`，但基础版已足够满足题目要求。
