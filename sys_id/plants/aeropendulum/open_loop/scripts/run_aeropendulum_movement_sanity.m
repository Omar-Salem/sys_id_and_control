 clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
fprintf("Manual movement check at configured limits; using configured actuator limits.\n");
fprintf("Host-side motor-off and angle checks have network/queue latency.\n");
movementCheck = AeropendulumMovementCheck(cfg);
rawRun = movementCheck.run();
dataDirectory = fullfile(plantRoot, "data");
if ~isfolder(dataDirectory)
    mkdir(dataDirectory);
end
outputPath = fullfile(dataDirectory, "aeropendulum_movement_sanity_" + ...
    string(datetime("now", "Format", "yyyyMMdd_HHmmss")) + ".mat");
save(outputPath, "cfg", "rawRun");
fprintf("Movement-check capture saved to %s\n", outputPath);
