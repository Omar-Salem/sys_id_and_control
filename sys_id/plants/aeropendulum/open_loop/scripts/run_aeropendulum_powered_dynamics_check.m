% Targeted hardware capture after the offline powered-model comparison.
% Completed trials are reused. Clear data/powered_dynamics_check for a new session.
scriptRoot=fileparts(mfilename('fullpath'));
plantRoot=fileparts(fileparts(scriptRoot));
cfg=config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
cacheDirectory=fullfile(plantRoot,'data','stage_cache');
savedDynamics=load(fullfile(cacheDirectory,'dynamics.mat'),'systemDynamics');
savedMap=load(fullfile(cacheDirectory,'refinement.mat'),'equilibriumMap');
savedData=load(fullfile(cacheDirectory,'identification.mat'),'identification');
dynamics=savedDynamics.systemDynamics;
map=savedMap.equilibriumMap;
policy=AeropendulumIdentificationPolicy(map,cfg.safeStep.maximumExcursionFromHangingDegrees);
% Stay inside the previously exercised identification command range.
bounds=policy.operating_envelope_limits(cfg,dynamics);
levels=[bounds(1);mean(bounds);bounds(2);mean(bounds);bounds(1)];
off=double(signals.ActuatorInput.lower_limit(cfg.actuators));
levels=[off;levels;off];
holdSampleCount=ceil(2*dynamics.SettlingTime*cfg.mcu.sampleRateHz);
commands=signals.StaircaseInput.build(cfg.actuators,levels,holdSampleCount);
trialCount=numel(savedData.identification.Validation.ExperimentName);
% Apply the existing filtered-angle protection at the acquisition ceiling.
cfg.controller.maximumAngleDegrees=min(cfg.controller.maximumAngleDegrees, ...
    cfg.safeStep.maximumExcursionFromHangingDegrees);
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
guard=AeropendulumBaselineGuard(deg2rad(cfg.validation.movementDiscovery.maximumRestSpanDegrees), ...
    cfg.validation.movementDiscovery.maximumRestWaitSeconds);
outputDirectory=fullfile(plantRoot,'data','powered_dynamics_check');
if ~isfolder(outputDirectory), mkdir(outputDirectory); end
fprintf('Powered dynamics check: %d trials, %.1f seconds each plus hanging-rest checks.\n', ...
    trialCount,numel(commands)/cfg.mcu.sampleRateHz);
fprintf('ESC sequence (us): %s; filtered-angle ceiling %.1f degrees.\n', ...
    mat2str(levels'),cfg.controller.maximumAngleDegrees);
for trial=1:trialCount
    outputPath=fullfile(outputDirectory,sprintf('trial_%02d.mat',trial));
    if isfile(outputPath)
        cached=load(outputPath,'cfg','commands');
        assert(isequaln(cached.cfg,cfg) && isequal(cached.commands,commands), ...
            'PoweredDynamicsCheck:CacheMismatch','Cached trial differs from this experiment. Start a new session.');
        fprintf('Loading completed powered dynamics trial %d/%d.\n',trial,trialCount);
        continue
    end
    baselineRadians=guard.wait(cfg,protocol);
    name=sprintf('aeropendulum powered dynamics check %d/%d',trial,trialCount);
    [rawRun,status]=AeropendulumEquilibriumAcquisition.capture_sequence( ...
        cfg,protocol,commands,name,baselineRadians,@acquisition.Firmware.read_interactive_hardware_run);
    evidencePath=fullfile(outputDirectory,sprintf('trial_%02d_evidence.mat',trial));
    save(evidencePath,'cfg','commands','baselineRadians','rawRun','status');
    assert(~status.Rejected,'PoweredDynamicsCheck:CaptureRejected','%s Evidence saved: %s',status.Reason,evidencePath);
    acquisition.RunValidator.validate_acquisition(rawRun,commands,protocol,cfg.mcu.sampleRateHz,name);
    guard.wait(cfg,protocol);
    save(outputPath,'cfg','commands','baselineRadians','rawRun','status');
end
fprintf('Powered dynamics evidence saved to %s.\n',outputDirectory);
