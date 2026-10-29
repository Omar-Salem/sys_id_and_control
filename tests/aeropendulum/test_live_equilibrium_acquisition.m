function tests = test_live_equilibrium_acquisition
tests=functiontests(localfunctions);
end

function testReachesConfiguredExcursionThenStaircasesDown(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("normal",varargin{:});
[raw,actual,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyFalse(testCase,status.AngleLimitReached);
verifyEqual(testCase,max(double(raw.u)),1150);
verifyGreaterThanOrEqual(testCase,max(rad2deg(1.6-raw.y(:,1))),50-1e-10);
verifyTrue(testCase,any(actual.Directions=="Descending"));
down=actual.LevelsUs(actual.Directions=="Descending");
verifyGreaterThanOrEqual(testCase,min(down),1105);
lastPowered=find(raw.u~=1000,1,'last');
verifyEqual(testCase,raw.u(lastPowered),1105);
verifyEqual(testCase,raw.u(lastPowered+1),1000);
verifyEqual(testCase,raw.u(end),1000);
verifyLessThan(testCase,numel(raw.t),numel(plan.Commands));
verifyTrue(testCase,contains(status.Reason,'Reached configured maximum excursion'));
result=AeropendulumEquilibriumMap.analyze(cfg,actual,raw);
verifyTrue(testCase,result.Deadzone.Confirmed);
verifyEqual(testCase,result.Deadzone.LowerBoundUs,1100);
quiet=actual.LevelsUs>1000 & actual.LevelsUs<=1100 & actual.Directions=="Ascending";
verifyLessThan(testCase,max(actual.HoldEnds(quiet)-actual.HoldStarts(quiet)+1),plan.SamplesPerLevel);
verifyFalse(testCase,any(result.Holds.Stable(quiet)));
end

function testConfiguredExcursionOverridesAngleTargetsAndAppearsInLogs(testCase)
[cfg,protocol,dynamics,plan]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=35;
read=@(varargin) simulate("normal",varargin{:});
log=evalc('[raw,~,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);');
verifyEqual(testCase,max(double(raw.u)),1135);
verifyFalse(testCase,status.AngleLimitReached);
verifyTrue(testCase,contains(log,'ASC 1135 us -> 35.00 ° (0.6109 rad) / 35.0 ° (0.6109 rad)'));
verifyTrue(testCase,contains(log,'DESC 1105 us -> 5.00 ° (0.0873 rad) / 35.0 ° (0.6109 rad)'));
end

function testTargetProbeUsesOnlyApproachProbeAndReturn(testCase)
[cfg,protocol,dynamics,~]=fixture();
plan=AeropendulumEquilibriumRefinement.probe_plan(cfg,dynamics,1110,1115);
read=@(varargin) simulate("normal",varargin{:});
[raw,actual,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyFalse(testCase,status.AngleLimitReached);
verifyEqual(testCase,unique(double(raw.u)),[1000;1110;1115]);
verifyTrue(testCase,any(actual.LevelsUs==1115 & actual.Directions=="Ascending"));
verifyEqual(testCase,raw.u(end),1000);
end

function testAngleCrossingStartsDescendingInsteadOfAborting(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("crossing",varargin{:});
[raw,~,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyFalse(testCase,status.AngleLimitReached);
verifyTrue(testCase,contains(status.Reason,'staircase descending'));
verifyEqual(testCase,raw.u(end),1000);
verifyLessThanOrEqual(testCase,max(double(raw.u)),1120);
end

function testNonfiniteFilteredSampleRequestsMotorOff(testCase)
[cfg,protocol,dynamics,plan]=fixture();
read=@(varargin) simulate("nonfinite",varargin{:});
[raw,~,status]=AeropendulumEquilibriumAcquisition.run(cfg,protocol,plan,dynamics,read);
verifyTrue(testCase,status.AngleLimitReached);
verifyEqual(testCase,raw.u(end),1000);
verifyTrue(testCase,contains(status.Reason,'Nonfinite'));
end

function raw = simulate(mode,mcu,~,off,maximum,lead,command,observe,recover,~,reportProgress,optionName,closeOnStop)
assert(optionName=="CloseOnStop" && closeOnStop);
assert(lead>=ceil(.5*mcu.sampleRateHz),'Simulation:ShortLead', ...
    'Live acquisition must leave the configured half-second streaming headroom.');
raw=struct('t',zeros(0,1),'u',zeros(0,1),'y',zeros(0,2));
recovery=[];
for k=1:maximum
    if isempty(recovery)
        if k==1, u=off; else, u=command(raw); end
    else
        u=recovery(1); recovery(1)=[];
    end
    angle=max(0,double(u)-1100);
    if mode=="crossing" && u>=1120, angle=70; end
    pitch=1.6-deg2rad(angle);
    if mode=="nonfinite" && u>=1120, pitch=NaN; end
    raw.t(end+1,1)=(k-1)*20000;
    raw.u(end+1,1)=u;
    raw.y(end+1,:)=[pitch,100]; % Diagnostic angle must never control the sweep.
    if isempty(recovery) && observe(raw)
        if closeOnStop, break; end
        recovery=recover(raw);
    end
    reportProgress(k,maximum);
end
raw.requestedInput=raw.u;
end

function [cfg,protocol,dynamics,plan]=fixture()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
cfg.mcu.sampleRateHz=50;
cfg.safeStep.maximumExcursionFromHangingDegrees=50;
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics=struct('Tau',.1,'SettlingTime',.4,'InputDelay',.1);
plan=AeropendulumEquilibriumAcquisition.plan(cfg,dynamics);
end
