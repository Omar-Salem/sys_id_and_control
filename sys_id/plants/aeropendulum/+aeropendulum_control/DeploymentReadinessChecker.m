classdef DeploymentReadinessChecker
    methods (Static)
        function result = run(cfg,implementation,robustness,identification)
        s=cfg.controller; p=implementation.Plant;
        holds=identification.EquilibriumMap.Holds;
        stable=holds.AngleFromHangingDegrees(holds.Stable);
        maximumMeasured=NaN;
        if ~isempty(stable), maximumMeasured=max(stable); end
        coverage=~isempty(stable) && maximumMeasured>=s.maximumAngleDegrees;
        v=p.ActuatorSpanUs/p.CommandSpanUs;
        effective=max(0,v-p.NormalizedDeadband);
        authority=double(v>p.NormalizedDeadband)*(p.OnsetRatio+p.LinearRatio*effective+p.QuadraticRatio*effective^2);
        requiredAuthority=sin(p.MaximumAngle)*(1+s.holdingTorqueReserveFraction);
        holding=authority>=requiredAuthority;
        project=isfolder(cfg.closedLoopMCUProject.path) && ...
            isfile(fullfile(cfg.closedLoopMCUProject.path,'platformio.ini'));
        benchmarkPassed=false;
        if isfile(s.targetBenchmarkPath)
            saved=load(s.targetBenchmarkPath,'benchmark');
            if ismember('benchmark',fieldnames(saved))
                required={'Fingerprint','Target','MaximumUpdateSeconds','PeakMemoryBytes'};
                if all(ismember(required,fieldnames(saved.benchmark)))
                    for index=1:numel(saved.benchmark)
                        b=saved.benchmark(index);
                        matches=string(b.Fingerprint)==implementation.Fingerprint && ...
                            string(b.Target)==string(s.target);
                        timing=isfinite(b.MaximumUpdateSeconds) && b.MaximumUpdateSeconds>0 && ...
                            b.MaximumUpdateSeconds<=p.SampleTimeSeconds*s.maximumExecutionBudgetFraction;
                        memory=isfinite(b.PeakMemoryBytes) && b.PeakMemoryBytes>0 && ...
                            b.PeakMemoryBytes<=s.maximumControllerMemoryBytes;
                        benchmarkPassed=benchmarkPassed || (matches && timing && memory);
                    end
                end
            end
        end
        numericalParity=false;
        if ismember('NumericalVerification',fieldnames(implementation))
            verification=implementation.NumericalVerification;
            numericalParity=verification.Passed && verification.Fingerprint==implementation.Fingerprint;
        end
        backendAvailable=~isempty(which('coder.config')) && license('test','MATLAB_Coder');
        names=["nonlinear scenario robustness";"measured equilibrium coverage";"horizontal holding reserve"; ...
            "target runtime and memory benchmark";"closed-loop firmware project";"full reference range exercised";"code generation backend available";"generated C numerical parity"];
        passed=[robustness.ControllerIsRobust;coverage;holding;benchmarkPassed;project; ...
            min(s.validationAnglesDegrees)<=0 && max(s.validationAnglesDegrees)>=s.maximumAngleDegrees; ...
            backendAvailable;numericalParity];
        details=[string(robustness.EvidenceLevel); ...
            string(sprintf('Stable measured coverage %.2f° (%.4f rad); requested %.2f° (%.4f rad)', ...
                maximumMeasured,deg2rad(maximumMeasured),s.maximumAngleDegrees,p.MaximumAngle)); ...
            string(sprintf('Maximum modeled torque / gravity torque %.4f; required %.4f with %.1f%% reserve', ...
                authority,requiredAuthority,100*s.holdingTorqueReserveFraction)); ...
            "Benchmark must match this implementation fingerprint and target"; ...
            "Target project must contain platformio.ini"; ...
            "Validation references must cover the entire requested range"; ...
            "MATLAB Coder must be installed and licensed"; ...
            "Generated C commands must pass command-resolution parity for this implementation fingerprint"];
        checks=table(names,passed,details,'VariableNames',{'Check','Passed','Detail'});
        result=struct('Checks',checks,'ControllerIsDeploymentReady',all(passed), ...
            'TargetTimingVerified',benchmarkPassed,'EvidenceLevel',robustness.EvidenceLevel);
        disp(checks);
        end
    end
end
