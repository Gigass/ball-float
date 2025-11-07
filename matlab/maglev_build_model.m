function model = maglev_build_model(modelName)
%MAGLEV_BUILD_MODEL 生成最简磁悬浮 Simulink 模型
%   控制器 -> 饱和 -> 非线性力 -> 双积分 -> 位置反馈

if nargin < 1 || strlength(modelName) == 0
    modelName = "maglev_simple";
else
    modelName = string(modelName);
end

maglev = maglev_init(); %#ok<NASGU>
load_system('simulink');

modelFile = modelName + ".slx";
if bdIsLoaded(modelName)
    close_system(modelName,0);
end
if exist(modelFile,"file")
    delete(modelFile);
end

new_system(modelName);
set_param(modelName,'StopTime','5','Solver','ode45');

% Reference
add_block('simulink/Sources/Constant',blk(modelName,'Ref'), ...
    'Value','maglev.y_ref','Position',[40 80 100 110]);

% Sum e = r - y
add_block('simulink/Math Operations/Sum',blk(modelName,'Sum'), ...
    'Inputs','+-','Position',[140 80 170 110]);

% PID
add_block('simulink/Continuous/PID Controller',blk(modelName,'PID'), ...
    'P','maglev.pid.Kp','I','maglev.pid.Ki','D','maglev.pid.Kd', ...
    'InitialConditionForIntegrator','0','InitialConditionForFilter','0', ...
    'Position',[200 70 260 120]);

% Saturation for current
add_block('simulink/Discontinuities/Saturation',blk(modelName,'CurrentSat'), ...
    'UpperLimit','maglev.current.max','LowerLimit','maglev.current.min', ...
    'Position',[290 70 330 120]);

% Nonlinear force implementation via standard blocks
add_block('simulink/Math Operations/Product',blk(modelName,'CurrentSq'), ...
    'Inputs','**','Position',[370 70 410 120]);
add_block('simulink/Discontinuities/Saturation',blk(modelName,'GapSat'), ...
    'UpperLimit','inf','LowerLimit','maglev.y_floor', ...
    'Position',[370 170 410 210]);
add_block('simulink/Math Operations/Product',blk(modelName,'GapSq'), ...
    'Inputs','**','Position',[440 170 480 210]);
add_block('simulink/Math Operations/Divide',blk(modelName,'ForceRatio'), ...
    'Position',[440 90 500 140]);
add_block('simulink/Math Operations/Gain',blk(modelName,'ForceGain'), ...
    'Gain','maglev.Kf/maglev.m','Position',[520 90 570 140]);
add_block('simulink/Math Operations/Sum',blk(modelName,'AccelSum'), ...
    'Inputs','+--','Position',[600 90 630 140]);
add_block('simulink/Sources/Constant',blk(modelName,'Gravity'), ...
    'Value','maglev.g','Position',[520 150 560 180]);
add_block('simulink/Math Operations/Gain',blk(modelName,'DampGain'), ...
    'Gain','maglev.damp/maglev.m','Position',[520 30 570 60]);

% Integrators
add_block('simulink/Continuous/Integrator',blk(modelName,'Velocity'), ...
    'InitialCondition','maglev.v0','Position',[580 70 610 120]);
add_block('simulink/Continuous/Integrator',blk(modelName,'Position'), ...
    'InitialCondition','maglev.y0','Position',[650 70 680 120]);

% Output scope/log
add_block('simulink/Sinks/Scope',blk(modelName,'Scope'), ...
    'NumInputPorts','2','Position',[740 40 800 140]);
add_block('simulink/Sinks/To Workspace',blk(modelName,'ToWs'), ...
    'VariableName','y_log','SaveFormat','Array','Position',[740 150 800 180]);

% Connections
add_line(modelName,'Ref/1','Sum/1');
add_line(modelName,'Position/1','Sum/2');
add_line(modelName,'Sum/1','PID/1');
add_line(modelName,'PID/1','CurrentSat/1');
add_line(modelName,'CurrentSat/1','CurrentSq/1');
add_line(modelName,'CurrentSat/1','CurrentSq/2');
add_line(modelName,'Position/1','GapSat/1');
add_line(modelName,'GapSat/1','GapSq/1');
add_line(modelName,'GapSat/1','GapSq/2');
add_line(modelName,'CurrentSq/1','ForceRatio/1');
add_line(modelName,'GapSq/1','ForceRatio/2');
add_line(modelName,'ForceRatio/1','ForceGain/1');
add_line(modelName,'ForceGain/1','AccelSum/1');
add_line(modelName,'Gravity/1','AccelSum/2');
add_line(modelName,'Velocity/1','DampGain/1');
add_line(modelName,'DampGain/1','AccelSum/3');
add_line(modelName,'AccelSum/1','Velocity/1');
add_line(modelName,'Velocity/1','Position/1');
add_line(modelName,'Position/1','Scope/1');
add_line(modelName,'CurrentSat/1','Scope/2');
add_line(modelName,'Position/1','ToWs/1');

save_system(modelName);
if nargout > 0
    model = modelName;
end
end

function name = blk(model, blkName)
name = model + "/" + blkName;
end
