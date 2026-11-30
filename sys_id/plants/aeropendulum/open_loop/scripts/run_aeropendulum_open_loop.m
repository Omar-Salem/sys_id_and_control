clc; clear; close all;
plantRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
workflow = AeropendulumIdentificationWorkflow(plantRoot);
result = run_identification(cfg,protocol,workflow, ...
    fullfile(plantRoot,'data','aeropendulum_open_loop.mat'), ...
    @acquisition.RunAcquisition.acquire_raw_run,@acquisition.Firmware.read_interactive_hardware_run);
