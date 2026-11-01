function h = build_autotune_harness(folder)
%BUILD_AUTOTUNE_HARNESS TEST-ONLY closed-loop harness for fsw_autotune.
%   h = build_autotune_harness(folder) builds and saves harness_autotune.slx
%   in folder (a temporary folder in the tests) and returns its name.
%
%   The mode logic harness (build_mode_logic_harness.m) with fsw_autotune
%   (1 kHz) spliced in between fsw_rate_ctrl and fsw_allocation, as in the
%   flight core's rate task: demand -> fsw_autotune -> fsw_allocation.
%   AllocLog comes back through a Unit Delay (previous step), ModeLogicStatus
%   through a rate transition. New outputs: demand_out (with the excitation),
%   at_gains, at_status; everything else is as in the mode logic harness.
%   Variables it needs: those of the mode logic harness, plus at, at_x0.
h0 = build_mode_logic_harness(folder);
h = 'harness_autotune';
if bdIsLoaded(h)
    close_system(h, 0);
end
delete_line(h0, 'fsw_rate_ctrl/1', 'fsw_allocation/1');
add_block('simulink/Ports & Subsystems/Model', [h0 '/fsw_autotune'], ...
    'ModelName', 'fsw_autotune', 'Position', [1830 300 1880 420]);
add_block('simulink/Signal Attributes/Rate Transition', [h0 '/rt_ml_status_1k'], ...
    'Position', [1700 340 1720 360], 'OutPortSampleTime', '1e-3', ...
    'Integrity', 'on', 'Deterministic', 'off');
add_block('simulink/Discrete/Unit Delay', [h0 '/alloc_log_prev'], ...
    'Position', [1760 380 1800 420], 'InitialCondition', '0', 'SampleTime', '1e-3');
outs = {'demand_out', 'TorqueThrustDemand'; 'at_gains', 'RateGains'
        'at_status', 'AutotuneStatus'};
for k = 1:size(outs, 1)
    add_block('simulink/Sinks/Out1', [h0 '/' outs{k, 1}], ...
        'Position', [2400 940 + 50*k 2430 954 + 50*k], ...
        'OutDataTypeStr', ['Bus: ' outs{k, 2}], 'SampleTime', '1e-3');
end
w = {'fsw_rate_ctrl/1', 'fsw_autotune/1', 'demand'
     'state_source/1', 'fsw_autotune/2', 'vehicle_state'
     'rt_mode_1k/1', 'fsw_autotune/3', 'flight_mode_1k'
     'fsw_mode_logic/5', 'rt_ml_status_1k/1', 'ml_status'
     'rt_ml_status_1k/1', 'fsw_autotune/4', 'ml_status_1k'
     'fsw_allocation/3', 'alloc_log_prev/1', 'alloc_log'
     'alloc_log_prev/1', 'fsw_autotune/5', 'alloc_log_prev'
     'fsw_autotune/1', 'fsw_allocation/1', 'demand_out'
     'fsw_autotune/1', 'demand_out/1', 'demand_out'
     'fsw_autotune/2', 'at_gains/1', 'at_gains'
     'fsw_autotune/3', 'at_status/1', 'at_status'};
for k = 1:size(w, 1)
    l = add_line(h0, w{k, 1}, w{k, 2}, 'autorouting', 'smart');
    set_param(l, 'Name', w{k, 3});
end
save_system(h0, fullfile(folder, [h '.slx']));
delete(fullfile(folder, [h0 '.slx']));
end
