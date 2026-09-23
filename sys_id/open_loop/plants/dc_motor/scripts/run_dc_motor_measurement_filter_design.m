clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");
cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, cfg.outputs);

noiseProfile = run_noise_profile(cfg, protocol);
systemDynamics = run_system_dynamics(cfg, protocol);

designer = MeasurementFilterDesigner();
filterDesign = designer.run(cfg, noiseProfile, systemDynamics);

generator = MeasurementFilterCodeGenerator();
filterCodegen = generator.run( ...
    cfg.openLoopMCUProject.path, ...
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
policy = DcMotorSystemDynamicsInputPolicy();
result = run_system_dynamics_experiment(policy, cfg, protocol);
end
