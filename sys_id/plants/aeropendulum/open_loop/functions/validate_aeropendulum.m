function result = validate_aeropendulum(cfg, stepCommandUs, acquireRun)
% Validate output sanity and fit dynamics using one fixed ESC step command.
arguments
    cfg struct
    stepCommandUs (1, 1) double {mustBeFinite, mustBePositive}
    acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
end

limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
if size(limits, 1) ~= 1 || stepCommandUs <= limits(1, 1) || stepCommandUs > limits(1, 2)
    error('AeropendulumValidation:InvalidStepCommand', ...
        'The fixed step requires one actuator and must be above baseline within its configured limits.');
end
protocol = acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators, cfg.outputs);
planner = SystemDynamicsPlanner( ...
    AeropendulumSystemDynamicsInputPolicy(stepCommandUs), cfg, protocol);
plan = planner.run();
rawRuns = struct('OutputSanity', {cell(0, 1)}, 'SystemDynamics', {cell(0, 1)});
result = struct('Protocol', protocol, 'StepCommandUs', stepCommandUs, ...
    'OutputSanity', [], 'SystemDynamics', [], 'RawRuns', rawRuns, 'Passed', false);
workflowTimer = tic;
currentStage = "OutputSanity";
try
    %% Stage 1: increase command until the three pitch-angle targets are reached.
    result.OutputSanity = validate_aeropendulum_output_sanity(cfg, protocol, @capture_run);

    %% Stage 2: fit the response to the fixed ESC step command.
    currentStage = "SystemDynamics";
    acquirer = SystemDynamicsAcquisition(cfg, protocol, @capture_run);
    analysis = SystemDynamicsAnalysis(cfg);
    result.SystemDynamics = analysis.run_candidate(plan, acquirer);

    result.RawRuns = rawRuns;
    result.Passed = true;
    fprintf('\nAeropendulum validation completed in %.2f seconds.\n', toc(workflowTimer));
catch validationError
    fprintf('\nAeropendulum validation failed at %s in %.2f seconds.\n', ...
        currentStage, toc(workflowTimer));
    rethrow(validationError);
end

    function rawRun = capture_run(runCfg, runProtocol, commands, runName)
        rawRun = acquireRun(runCfg, runProtocol, commands, runName);
        rawRuns.(currentStage){end + 1, 1} = rawRun;
    end
end
