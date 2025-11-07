function maglev = maglev_init()
%MAGLEV_INIT 基础磁悬浮参数（最简模型）

maglev = struct();

% 物理量
maglev.m = 0.02;       % kg
maglev.g = 9.81;       % m/s^2
maglev.Kf = 2.2e-5;    % N·m^2/A^2

% 目标间隙
maglev.y_ref = 0.01;   % m
maglev.y0 = 0.0095;    % m 初始位置略低
maglev.v0 = 0;         % m/s
maglev.y_floor = 0.001;  % m

% 控制器以“电流命令”为输出
maglev.current.max = 5;   % A
maglev.current.min = 0;   % A

% PID 初值（可在 Simulink 中直接调节）
maglev.pid.Kp = 18;
maglev.pid.Ki = 220;
maglev.pid.Kd = 0.6;

% 平衡电流（供参考，可作为前馈）
maglev.i_eq = sqrt(maglev.m * maglev.g * maglev.y_ref^2 / maglev.Kf);
maglev.damp = 0.03;   % 线性阻尼系数 (N·s/m)

% 扰动配置（参考阶跃 + 外力脉冲，可选）
maglev.dist.enable = 0;
maglev.dist.time = 2;          % s
maglev.dist.ref_step = 0.002;  % m
maglev.dist.force = 1.0;       % N 额外向下力
maglev.dist.duration = 0.2;    % s

assignin('base','maglev',maglev);
end
