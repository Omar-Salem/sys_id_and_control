clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
repoRoot = fileparts(fileparts(fileparts(fileparts(plantRoot))));
configPath = fullfile(plantRoot, "config.json");
measurementFilterLibraryPath = fullfile( ...
    repoRoot, ...
    "firmware", ...
    "plants", ...
    "dc_motor", ...
    "dc_motor_common");
cfg = config.ProjectConfig.build_cfg(configPath);
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, cfg.outputs);
generator = measurement_filtering.codegen.MeasurementFilterCodeGenerator();
generator.clear_generated_filter(measurementFilterLibraryPath);

systemDynamics = run_system_dynamics(cfg, protocol);
noiseProfile = run_noise_profile(cfg, protocol);

designer = measurement_filtering.MeasurementFilterDesigner();
filterDesign = designer.run(cfg, noiseProfile, systemDynamics);

filterCodegen = generator.run( ...
    measurementFilterLibraryPath, ...
    filterDesign);

filter_type = filterDesign.FilterType;
filter_sections = filterDesign.SecondOrderSections;
filter_codegen_path = filterCodegen.Path;

function result = run_noise_profile(cfg, protocol)
policy = DcMotorNoiseProfilePolicy();
analysis = NoiseProfileAnalysis(policy, cfg, protocol);
result = analysis.run();
end

function result = run_system_dynamics(cfg, protocol)
planner = SystemDynamicsPlanner( ...
    DcMotorSystemDynamicsInputPolicy(), cfg, protocol);
acquisition = SystemDynamicsAcquisition(cfg, protocol);
analysis = SystemDynamicsAnalysis(cfg);
plan = planner.run();
result = analysis.run_candidates(plan, acquisition);
end
