clc;
clear;
close all;


scriptRoot = fileparts(mfilename('fullpath'));
plantRoot = fileparts(fileparts(scriptRoot));
mapPath = fullfile(plantRoot,'static_thrust_map.mat');
assert(isfile(mapPath),'ThrustMap:MissingArtifact', ...
    'No static_thrust_map.mat found. Run run_thrust_stand_static_map first.');
result = load(mapPath);
fprintf('Static thrust map: %s\n',mapPath);
disp(result.mapTable);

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
end
xlabel('ESC pulse width (us)');
ylabel('Thrust (g)');
title('Static thrust map');
legend('Location','best');
grid on;
hold off;
