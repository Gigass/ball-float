function simOut = maglev_run()
%MAGLEV_RUN 构建并运行最简磁悬浮仿真

model = maglev_build_model("maglev_simple");
simOut = sim(model,'ReturnWorkspaceOutputs','on');

if isgraphics(1)
    close(1);
end
figure;
plot(simOut.tout, simOut.y_log(:,1), 'LineWidth',1.4);
hold on;
maglev = evalin('base','maglev');
yline(maglev.y_ref,'--r','参考');
xlabel('时间 (s)');
ylabel('位置 (m)');
title('磁悬浮位置响应');
grid on;

end
