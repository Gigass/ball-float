function [baseOut, distOut] = maglev_run_disturbance()
%MAGLEV_RUN_DISTURBANCE 展示无扰动与扰动下的响应

% 基线
maglev_init();
baseOut = maglev_run();

% 扰动：参考阶跃 + 外力脉冲
maglev = maglev_init();
maglev.dist.enable = 1;
assignin('base','maglev',maglev);
distOut = maglev_run();

figure;
plot(baseOut.tout, baseOut.y_log(:,1),'LineWidth',1.2);
hold on;
plot(distOut.tout, distOut.y_log(:,1),'--','LineWidth',1.2);
yline(maglev.y_ref,'-.r','参考');
legend('无扰动','扰动','参考');
xlabel('时间 (s)');
ylabel('位置 (m)');
title('扰动下的磁悬浮响应');
grid on;
end
