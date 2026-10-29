clc;
clear;
close all;


scriptRoot = fileparts(mfilename('fullpath'));
plantRoot = fileparts(fileparts(scriptRoot));
mapPath = fullfile(plantRoot,'static_thrust_map.mat');
if ~isfile(mapPath)
    view_acquisition_checkpoint(plantRoot);
    return
end
result = load(mapPath);
fprintf('Static thrust map: %s\n',mapPath);
disp(result.mapTable);
calibrationPassed = false;
if ismember('thrustMapValidation',fieldnames(result))
    calibrationPassed = result.thrustMapValidation.Passed;
    fprintf('Calibration acceptance: %s\n',status_text(calibrationPassed));
    disp(result.thrustMapValidation.Checks);
else
    fprintf('Calibration acceptance: unavailable in this artifact.\n');
end
verificationPassed = false;

[breaks,coefficients,pieces,order] = unmkpp(result.thrustMapFitNewton);
piecewiseTable = array2table(coefficients,'VariableNames',cellstr(compose('c%d',order-1:-1:0)));
piecewiseTable = addvars(piecewiseTable,breaks(1:pieces)',breaks(2:pieces+1)', ...
    'Before',1,'NewVariableNames',{'StartUs','EndUs'});
fprintf('Piecewise polynomial: thrust in N; coefficients use x = commandUs - StartUs, highest power first.\n');
disp(piecewiseTable);

x = unique([linspace(breaks(1),breaks(end),500),breaks]);
figure('Name','Static thrust map','NumberTitle','off');
if ismember('uncertaintyGrams',result.mapTable.Properties.VariableNames)
    errorbar(result.mapTable.escPulseWidthUs,result.mapTable.thrustGrams, ...
        result.mapTable.uncertaintyGrams,'ko','DisplayName','Measured thrust with uncertainty budget');
else
    plot(result.mapTable.escPulseWidthUs,result.mapTable.thrustGrams,'ko', ...
        'DisplayName','Measured thrust');
end
hold on;
plot(x,ppval(result.thrustMapFitNewton,x)/9.80665e-3,'-', ...
    'DisplayName','Piecewise thrust fit');
if any(strcmp(fieldnames(result),'verificationRecord'))
    verification=result.verificationRecord;
    errorbar(verification.Checks.CommandUs,verification.Checks.MeasuredGrams, ...
        verification.Acquisition.UncertaintyGrams,'rx','DisplayName','Independent validation readings');
    disp(verification.Checks);
    verificationPassed = verification.Passed;
    fprintf('Independent prediction verification: %s\n',status_text(verificationPassed));
    fprintf('Residual = measured - predicted.\n');
    disp(ThrustStandMapVerification.error_statistics(verification.Checks));
else
    fprintf('Independent prediction verification: unavailable in this artifact.\n');
end
fprintf('Map validation requirements for model fitting: %s\n', ...
    status_text(calibrationPassed && verificationPassed));
fprintf('Fitting also checks that all absolute input commands are inside the calibrated range.\n');
xlabel('ESC pulse width (us)');
ylabel('Thrust (g)');
title('Static thrust map');
legend('Location','best');
grid on;
hold off;


function text = status_text(passed)
text = reporting.StatusText.pass_fail(passed);
end

function view_acquisition_checkpoint(plantRoot)
path = fullfile(plantRoot,'static_thrust_map_acquisition.mat');
assert(isfile(path),'ThrustMap:MissingArtifact', ...
    'No final map or acquisition checkpoint found in %s. Run run_thrust_stand_static_map.',plantRoot);
saved = load(path,'acquisitionRecord');
record = saved.acquisitionRecord;
fprintf('No final static_thrust_map.mat exists. Showing acquisition checkpoint: %s\n',path);
fprintf('Acquisition acceptance: %s\n',status_text(record.Passed));
complete = isfinite(record.ThrustGrams) & isfinite(record.UncertaintyGrams);
fprintf('Recorded levels: %d/%d. These readings are not a verified fitted map.\n', ...
    nnz(complete),numel(complete));
disp(table(record.CommandLevels,record.ThrustGrams,record.UncertaintyGrams, ...
    'VariableNames',{'CommandUs','ThrustGrams','UncertaintyGrams'}));
if ~isempty(record.Attempts)
    fprintf('Last acquisition attempt:\n');
    disp(record.Attempts{end});
end
for index = 1:numel(record.ReferenceChecks)
    fprintf('Reference check %d:\n',index);
    disp(record.ReferenceChecks{index});
end
referencePath = fullfile(plantRoot,'static_thrust_map_acquisition_reference.mat');
if isfile(referencePath)
    reference = load(referencePath,'acquisitionRecord');
    fprintf('Latest reference acquisition: %s\n',referencePath);
    fprintf('Reference acquisition acceptance: %s\n',status_text(reference.acquisitionRecord.Passed));
    if ~isempty(reference.acquisitionRecord.Attempts)
        disp(reference.acquisitionRecord.Attempts{end});
    end
end
fprintf(['The final map is saved only after acquisition, calibration checks and the verification stage finish.\n' ...
    'Review the attempt/reference diagnostics and the calibration console error before rerunning.\n' ...
    'The acquisition script starts a new run; it does not resume this checkpoint.\n']);
figure('Name','Thrust acquisition checkpoint (no final map)','NumberTitle','off');
errorbar(record.CommandLevels(complete),record.ThrustGrams(complete), ...
    record.UncertaintyGrams(complete),'ko','DisplayName','Recorded acquisition readings');
xlabel('ESC pulse width (us)');
ylabel('Thrust (g)');
title('Acquisition checkpoint — no verified fitted map');
legend('Location','best');
grid on;
end
