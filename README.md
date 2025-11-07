# 磁悬浮控制项目（MATLAB + Simulink 全流程指南）

本 README 既是项目主页，也是完整技术报告。它记录了从拿到题目开始的构思、模型假设、代码实现、调参与可视化结果，让没有背景的读者也能一步步搭建同样的系统。

**如何快速运行**
```matlab
% 1. 在 MATLAB 中定位到仓库根目录
addpath(genpath(pwd));

% 2. 运行最简悬浮仿真（输出曲线 + y_log）
simOut = maglev_run;

% 3. 运行扰动演示（无扰动 vs. 扰动对比）
[baseOut, distOut] = maglev_run_disturbance;

% 4. 若需手动查看模型
open_system('maglev_simple');
```
上述流程即可重现最终图像 `matlab/Figure_2.png` 及扰动对比曲线。

---

## 1. 任务总览

| 项目目标 | 说明 |
| --- | --- |
| 被控对象 | 竖直方向的钢球，受重力与电磁力作用 |
| 执行器 | PID 控制的线圈电流，带饱和限制 |
| 传感器 | 直接读取球的位移（可扩展噪声/滤波） |
| 控制策略 | 位置误差 → PID → 电流命令 + 线性阻尼反馈 |
| 仿真平台 | MATLAB 脚本自动生成 `maglev_simple.slx` 并运行 |
| 输出成果 | 仿真脚本、Simplified Simulink 模型、无扰动/扰动曲线、说明文档 |

**亮点**  
1. **极简可复现**：仅三个核心脚本（`maglev_init.m`, `maglev_build_model.m`, `maglev_run.m`）即可复现稳定悬浮。  
2. **可选扰动**：`maglev_run_disturbance.m` 自动演示参考阶跃 + 外力脉冲下的鲁棒性。  
3. **一处调参**：所有物理参数、PID、阻尼、扰动配置都集中在 `maglev_init.m`，修改后重新运行即可。  
4. **文档对应实现**：`docs/project_analysis.md`、`docs/demo_v1.md` 与 README 同步更新，便于理解与复现。

---

## 2. 系统框架（从纸面图到思维导图）

参照题目的“控制器→电磁铁→小球→传感器”草图，我们整理出下列思维导图（源文件见 `docs/project_analysis.md` 描述）：

```mermaid
mindmap
  root((Maglev Control))
    参考输入
      y_ref
      可选阶跃扰动
    误差
      e = y_ref - y
    控制器
      PID (Kp, Ki, Kd)
      电流饱和
    磁力模型
      F = Kf * i^2 / y^2
      阻尼 c * v
    运动学
      m * ÿ = F - mg - c v
    传感器
      直接读取位置
    扰动演示
      参考阶跃
      向下脉冲力
    可视化
      位置曲线
      无扰动 vs 扰动对比
```

---

## 3. 需求与建模假设

| 项目元素 | 假设与说明 |
| --- | --- |
| **动力学** | `m ÿ = K_f i² / y² - m g - c ẏ`，`y ≥ y_floor` 防止除零。 |
| **执行器** | PID 输出即线圈电流，限制在 `[0, i_max]`，无额外滞后。 |
| **阻尼** | 线性阻尼 `c` 抑制振荡，可通过 `maglev_init.m` 调整。 |
| **参考值** | 默认 10 mm；可配置初始位置、参考阶跃。 |
| **扰动** | 通过 `maglev.dist` 实现：参考阶跃 `ref_step` + 外力脉冲 `force`，默认关闭。 |
| **仿真** | 脚本自动生成 `maglev_simple.slx`，使用 `ode45` 运行 5 s。 |

如需复用到不同场景，直接修改 `maglev_init.m` 顶部参数即可，脚本会自动同步到 Simulink。

---

## 4. 实现流程

### 4.1 仓库组织

```
docs/            # 需求分析与操作说明
matlab/          # MATLAB 脚本、图像
README.md        # 本报告
matlab/Figure_2.png  # 无扰动位置响应
```

### 4.2 项目结构详解

| 路径/文件 | 主要作用 |
| --- | --- |
| `docs/project_analysis.md` | 总结简化假设、动力学方程、控制结构、调参指南。 |
| `docs/demo_v1.md` | 快速上手指南，介绍如何运行 `maglev_run`、`maglev_run_disturbance` 与调参方法。 |
| `matlab/maglev_init.m` | 集中所有物理/控制/扰动参数，一处配置即可。 |
| `matlab/maglev_build_model.m` | 调用 Simulink API 生成 `maglev_simple.slx`，包含 PID、磁力、阻尼、扰动模块。 |
| `matlab/maglev_run.m` | 初始化 → 构建模型 → 仿真 → 绘制位置曲线。 |
| `matlab/maglev_run_disturbance.m` | 分别运行无扰动和扰动场景，绘制对比图。 |
| `matlab/Figure_2.png` | 当前默认参数下的收敛曲线，可直接用于报告。 |

### 4.3 主要脚本

1. **`maglev_init.m`**
   ```matlab
   maglev.m = 0.02;
   maglev.Kf = 2.2e-5;
   maglev.pid = struct('Kp',18,'Ki',220,'Kd',0.6);
   maglev.damp = 0.03;
   maglev.current.max = 5;
   maglev.dist = struct('enable',0,'time',2,...
                        'ref_step',0.002,'force',1,'duration',0.2);
   ```
   - 设置质量、磁力常数、参考间隙等基础参数。
   - `dist.enable` 控制扰动开关。

2. **`maglev_build_model.m`**
   - 自动生成 `maglev_simple.slx`：`Ref + Step → PID → Saturation → 非线性力 + 阻尼 → 双积分 → 反馈`。
   - 扰动经 `RefGate` / `ForceGate` 注入，可在 GUI 中直观查看。

3. **`maglev_run.m`**
   ```matlab
   model = maglev_build_model("maglev_simple");
   simOut = sim(model,'ReturnWorkspaceOutputs','on');
   plot(simOut.tout, simOut.y_log(:,1));
   ```
   - 自动绘制位置 vs. 时间曲线，并显示参考线。

4. **`maglev_run_disturbance.m`**
   ```matlab
   maglev_init();                baseOut = maglev_run();
   maglev = maglev_init();       maglev.dist.enable = 1;
   assignin('base','maglev',maglev);
   distOut = maglev_run();
   plot(baseOut.tout,...);  plot(distOut.tout,...);
   ```
   - 提供无扰动与扰动曲线对比。

---

## 5. 调参与演进

| 阶段 | 主要参数 | 现象 | 调整 |
| --- | --- | --- | --- |
| 初版 | `Kp=25, Ki=400, Kd=0.2, c=0` | 上升快但持续振荡 | 降 PID、加入线性阻尼 |
| 当前版 | `Kp=18, Ki=220, Kd=0.6, c=0.03` | 约 5 s 收敛，扰动后仍能回到 10 mm | 若需更快响应，可适度增大 `Kp/Ki` 或减小 `damp` |
| 扰动演示 | `dist.enable=1, ref_step=2 mm, force=1 N, duration=0.2 s` | 2 s 时参考上跳 + 外力脉冲，位置短暂波动后快速恢复 | 可根据需要放大 `ref_step/force`，用于验证不同鲁棒性场景 |

调参建议：  
1. 先增大 `Kp/Ki` 以缩短时间，再根据振荡情况调小 `Kp`、加 `Kd` 或提高阻尼。  
2. 当加入扰动时，可适当增大 `damp` 或减小 `ref_step/force`，观察系统裕度。

---

## 6. 仿真结果

![Maglev Response](matlab/Figure_2.png)

- 蓝线：无扰动位置响应；
- 橙线：扰动响应（2 s 时 2 mm 阶跃 + 1 N 脉冲），短暂波动后迅速回到参考；
- 红虚线：参考位置（10 mm）。

---

## 7. 操作指南

1. **运行基础仿真**
   ```matlab
   addpath(genpath(pwd));
   simOut = maglev_run;
   ```
2. **运行扰动演示**
   ```matlab
   [baseOut, distOut] = maglev_run_disturbance;
   ```
3. **自定义扰动/参数**
   ```matlab
   maglev = maglev_init();
   maglev.dist.enable = 1;
   maglev.dist.ref_step = 0.003;
   maglev.dist.force = 1.5;
   assignin('base','maglev',maglev);
   simOut = maglev_run;
   ```
4. **调试建议**
   - 若出现发散：减小 `Kp/Ki` 或增大 `damp`。
   - 若响应过慢：增加 `Kp` 或减小 `damp`。
   - 若需更长仿真时间：修改 `set_param(model,'StopTime','T')`。

---

## 8. 扩展方向

1. **传感器真实化**：在反馈前加入噪声、滤波、采样保持模块，模拟光学位移传感器。
2. **执行器细化**：加入线圈电感 (`L di/dt`) 与驱动滞后，使电流调节更接近实际。
3. **前馈/非线性补偿**：根据平衡电流 `i_eq` 添加前馈或使用增益调度。
4. **多轴悬浮**：复制模型实现二维或多球悬浮，探索耦合控制。
5. **硬件验证**：使用 Simulink Coder 将控制器移植到实时目标或单片机进行实验。

---

## 9. 文档索引

| 文件 | 简介 |
| --- | --- |
| `docs/project_analysis.md` | 数学模型、假设、调参说明及扩展建议。 |
| `docs/demo_v1.md` | 快速上手、扰动演示、调参提示。 |

---

## 10. 关键代码摘要

1. **PID + 饱和**
   ```matlab
   error = y_ref - y;
   i_cmd = pid(error);
   i_cmd = min(max(i_cmd, maglev.current.min), maglev.current.max);
   ```

2. **磁力与阻尼**
   ```matlab
   y_eff = max(y, maglev.y_floor);
   force = maglev.Kf * i_cmd.^2 ./ (y_eff.^2);
   accel = (force - maglev.m * maglev.g) / maglev.m - maglev.damp/maglev.m * vel;
   ```

3. **扰动注入（参考）**
   ```matlab
   ref_signal = maglev.y_ref + maglev.dist.enable * step(t - maglev.dist.time) * maglev.dist.ref_step;
   ```

4. **扰动注入（外力）**
   ```matlab
   force_dist = maglev.dist.enable * pulse(t, maglev.dist.time, maglev.dist.duration, maglev.dist.force);
   accel = accel + force_dist / maglev.m;
   ```

通过这些片段及前文指导，任何读者都能快速复现磁悬浮控制系统，并根据需要扩展示例。
