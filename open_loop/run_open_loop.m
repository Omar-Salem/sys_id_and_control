function run_open_loop()
projectRoot = fileparts(mfilename("fullpath"));
repoRoot = fileparts(projectRoot);
stagePaths = [
    string(fullfile(repoRoot, "a0_system_dynamics.m"))
    string(fullfile(projectRoot, "sys_id", "a1_deadzone.m"))
    string(fullfile(projectRoot, "sys_id", "a2_identification.m"))
    string(fullfile(projectRoot, "sys_id", "a3_data_richness_checks.m"))
    string(fullfile(projectRoot, "sys_id", "a4_linear_model_fitting.m"))
    string(fullfile(projectRoot, "sys_id", "a5_linear_controller_design.m"))
    ];

originalFolder = pwd;
folderCleanup = onCleanup(@() cd(originalFolder));
previousPath = path;
pathCleanup = onCleanup(@() path(previousPath));
addpath(char(projectRoot));
cd(char(projectRoot));

for stageIndex = 1:numel(stagePaths)
    run_open_loop_stage(stageIndex, numel(stagePaths), stagePaths(stageIndex));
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
