clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");
cfg = config.ProjectConfig.build_cfg(configPath);
measurementFilterLibraryPath = cfg.commonMCULibrary.path;
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, cfg.outputs);
generator = measurement_filtering.codegen.MeasurementFilterCodeGenerator();
generator.clear_generated_filter(measurementFilterLibraryPath);

systemDynamics = run_system_dynamics(cfg, protocol);
noiseProfile = run_noise_profile(cfg, protocol, systemDynamics);

designer = measurement_filtering.MeasurementFilterDesigner();
filterDesign = designer.run(cfg, noiseProfile, systemDynamics);

filterCodegen = generator.run( ...
    measurementFilterLibraryPath, ...
    filterDesign);

filter_type = filterDesign.FilterType;
filter_sections = filterDesign.SecondOrderSections;
filter_codegen_path = filterCodegen.Path;

function result = run_noise_profile(cfg, protocol, systemDynamics)
policy = DcMotorNoiseProfilePolicy();
analysis = NoiseProfileAnalysis(policy, cfg, protocol, systemDynamics);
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
