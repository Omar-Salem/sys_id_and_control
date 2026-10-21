clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

caseNames = ["MotorAOnly", "MotorBOnly", "Simultaneous"];
caseLabels = ["Motor A only", "Motor B only", "Both motors simultaneously"];
activeMotors = {1, 2, [1 2]};
validationCases = struct();
casePassed = false(3, 1);
failureStages = strings(3, 1);

for caseIndex = 1:numel(caseNames)
    fprintf('\n========== %s ==========\n', caseLabels(caseIndex));
    selectedMotors = activeMotors{caseIndex};
    caseResult = run_motor_validation(cfg, selectedMotors, ...
        ActuatorIndices=selectedMotors, Label=caseLabels(caseIndex), ThrowOnFailure=false);
    validationCases.(caseNames(caseIndex)) = caseResult;
    casePassed(caseIndex) = caseResult.Passed;
    failureStages(caseIndex) = caseResult.Failure.Stage;
end

validationSummary = table(caseLabels.', casePassed, failureStages, ...
    'VariableNames', {'Case', 'Passed', 'FailedStage'});
disp(validationSummary);

% Keep the original aliases for the simultaneous case.
motorValidation = validationCases.Simultaneous;
protocol = motorValidation.Protocol;
outputSanity = motorValidation.OutputSanity;
systemDynamics = motorValidation.SystemDynamics;
noiseProfile = motorValidation.NoiseProfile;
sampleRateAudit = motorValidation.SampleRateAudit;
repeatability = motorValidation.Repeatability;
outputRange = motorValidation.OutputRange;
