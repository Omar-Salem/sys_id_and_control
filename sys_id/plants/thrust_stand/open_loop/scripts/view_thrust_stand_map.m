clc;
clear;
close all;

scriptRoot=fileparts(mfilename('fullpath'));
plantRoot=fileparts(fileparts(scriptRoot));
addpath(fileparts(fileparts(fileparts(plantRoot))));
setup_sys_id_paths;
path=fullfile(plantRoot,'data','thrust_stand_open_loop.mat');
assert(isfile(path),'ThrustMap:MissingArtifact', ...
    'No qualified voltage-aware map exists. Review the acquisition/verification checkpoints and run run_thrust_stand_open_loop.');
result=load(path);
ThrustStandCalibrationValidation.require_compatible(result,result.cfg);
disp(result.mapTable);disp(result.thrustMapValidation.Checks);
fprintf('Requested voltage range %.3f..%.3f V; common measured coverage %.3f..%.3f V.\n', ...
    result.thrustMap.RequestedVoltageRangeVolts,result.thrustMap.CommonVoltageRangeVolts);
fprintf('Fixed thrust error limit %.3f g; absolute scale accuracy remains unverified.\n', ...
    result.thrustMapValidation.MaximumThrustErrorGrams);
mapFigure=figure('Name','Voltage-aware static thrust map','NumberTitle','off');
layout=tiledlayout(1,2);
nexttile;hold on;
commands=linspace(result.thrustMap.CommandBoundsUs(1),result.thrustMap.CommandBoundsUs(2),200);
for index=1:numel(result.thrustMap.Slices)
    slice=result.thrustMap.Slices(index);
    rows=result.mapTable.targetVoltageVolts==slice.TargetVoltageVolts;
    errorbar(result.mapTable.escPulseWidthUs(rows),result.mapTable.thrustGrams(rows), ...
        result.mapTable.observedEnvelopeGrams(rows),'o','DisplayName',sprintf('Measured %.3f V session',slice.TargetVoltageVolts));
    volts=ppval(slice.VoltageCurve,commands);
    plot(commands,ThrustStandThrustMap.evaluate(commands,volts,result.thrustMap)/ThrustStandThrustMap.NewtonPerGram, ...
        'DisplayName',sprintf('PCHIP at measured %.3f V session voltages',slice.TargetVoltageVolts));
end
xlabel('ESC command (us)');ylabel('Static thrust (g)');grid on;legend('Location','best');
nexttile;hold on;
for index=1:numel(result.verificationRecords)
    verification=result.verificationRecords{index};
    checks=verification.Checks;
    scatter(checks.MeasuredVoltageVolts,checks.ResidualGrams,'DisplayName',sprintf('Target %.3f V',verification.TargetVoltageVolts));
    disp(checks);disp(verification.ErrorStatistics);
end
yline(result.thrustMapValidation.MaximumThrustErrorGrams,'--');
yline(-result.thrustMapValidation.MaximumThrustErrorGrams,'--');
xlabel('Measured ESC voltage (V)');ylabel('Measured minus predicted thrust (g)');grid on;legend('Location','best');
title(layout,'Static thrust: command and measured voltage');
exportgraphics(mapFigure,fullfile(plantRoot,'thrust_stand_open_loop.png'),'Resolution',200);
