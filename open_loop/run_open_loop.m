function run_open_loop()
projectRoot = fileparts(mfilename("fullpath"));
stageFolder = fullfile(projectRoot, "sys_id");
stageFiles = [
    "a1_system_dynamics.m"
    "a2_identification.m"
    "a3_data_richness_checks.m"
    "a4_linear_model_fitting.m"
    "a5_linear_controller_design.m"
    "a6_deadzone.m"
    ];

originalFolder = pwd;
folderCleanup = onCleanup(@() cd(originalFolder));
previousPath = path;
pathCleanup = onCleanup(@() path(previousPath));
addpath(char(projectRoot));
cd(char(projectRoot));

for stageIndex = 1:numel(stageFiles)
    stagePath = fullfile(stageFolder, stageFiles(stageIndex));
    run_open_loop_stage(stageIndex, numel(stageFiles), stagePath);
end

clear folderCleanup pathCleanup
end

function run_open_loop_stage(stageIndex, stageCount, stagePath)
if exist(char(stagePath), "file") ~= 2
    error("OpenLoop:MissingStageScript", ...
        "Open-loop stage script not found: %s", ...
        char(stagePath));
end

fprintf("\nOpen-loop stage %.0f of %.0f: %s\n", ...
    stageIndex, ...
    stageCount, ...
    char(stagePath));

assignin("base", "__sysid_open_loop_stage_path", stagePath);
stagePathCleanup = onCleanup(@() evalin("base", "clear __sysid_open_loop_stage_path"));
evalin("base", "run(__sysid_open_loop_stage_path);");

clear stagePathCleanup
end
