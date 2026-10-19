folder = "sys_id/plants/thrust_stand";
files = dir(fullfile(folder, "thrust_stand_static_map_manual_*.mat"));
[~, index] = max([files.datenum]);
result = load(fullfile(files(index).folder, files(index).name));

disp(result.mapTable)

x = linspace(result.mapTable.escPulseWidthUs(1), ...
    result.mapTable.escPulseWidthUs(end), 200);
plot(result.mapTable.escPulseWidthUs, result.mapTable.thrustGrams, "ko", ...
    x, ppval(result.thrustMapFitNewton, x) / 9.80665e-3, "-");
xlabel("ESC pulse width (us)");
ylabel("Thrust (g)");
grid on;