clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

motorCount = numel(cfg.actuators);
validationResults = cell(1, motorCount);
failureStages = strings(motorCount, 1);
for motorIndex = 1:motorCount
    label = string(cfg.actuators(motorIndex).name) + " only (other motor off)";
    validationResults{motorIndex} = run_motor_validation(cfg, motorIndex, ...
        ActuatorIndices=motorIndex, Label=label, ThrowOnFailure=false);
    failureStages(motorIndex) = validationResults{motorIndex}.Failure.Stage;
end
motorValidation = [validationResults{:}];
validationSummary = table(string({motorValidation.Label}).', ...
    [motorValidation.Passed].', failureStages, ...
    VariableNames=["Motor", "Passed", "FailedStage"]);
disp(validationSummary);

protocol = motorValidation(1).Protocol;
% Each cell corresponds to the same motor index in motorValidation.
outputSanity = {motorValidation.OutputSanity};
systemDynamics = {motorValidation.SystemDynamics};
noiseProfile = {motorValidation.NoiseProfile};
sampleRateAudit = {motorValidation.SampleRateAudit};
repeatability = {motorValidation.Repeatability};
outputRange = {motorValidation.OutputRange};
