classdef NonlinearControllerDeploymentReadinessChecker
    methods (Static)
        function result = run(implementation,robustness,settings,projectPath,sampleTimeSeconds,plantChecks)
        project=isfolder(projectPath) && ...
            isfile(fullfile(projectPath,'platformio.ini'));
        benchmarkPassed=false;
        if isfile(settings.targetBenchmarkPath)
            saved=load(settings.targetBenchmarkPath,'benchmark');
            if ismember('benchmark',fieldnames(saved))
                required={'Fingerprint','Target','MaximumUpdateSeconds','PeakMemoryBytes'};
                if all(ismember(required,fieldnames(saved.benchmark)))
                    for index=1:numel(saved.benchmark)
                        b=saved.benchmark(index);
                        matches=string(b.Fingerprint)==implementation.Fingerprint && ...
                            string(b.Target)==string(settings.target);
                        timing=isfinite(b.MaximumUpdateSeconds) && b.MaximumUpdateSeconds>0 && ...
                            b.MaximumUpdateSeconds<=sampleTimeSeconds*settings.maximumExecutionBudgetFraction;
                        memory=isfinite(b.PeakMemoryBytes) && b.PeakMemoryBytes>0 && ...
                            b.PeakMemoryBytes<=settings.maximumControllerMemoryBytes;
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
        names=["nonlinear scenario robustness";"target runtime and memory benchmark"; ...
            "closed-loop firmware project";"code generation backend available";"generated C numerical parity"];
        passed=[robustness.ControllerIsRobust;benchmarkPassed;project;backendAvailable;numericalParity];
        details=[string(robustness.EvidenceLevel); ...
            "Benchmark must match this implementation fingerprint and target"; ...
            "Target project must contain platformio.ini"; ...
            "MATLAB Coder must be installed and licensed"; ...
            "Generated C commands must pass command-resolution parity for this implementation fingerprint"];
        checks=[table(names,passed,details,'VariableNames',{'Check','Passed','Detail'});plantChecks];
        result=struct('Checks',checks,'ControllerIsDeploymentReady',all(checks.Passed), ...
            'TargetTimingVerified',benchmarkPassed,'EvidenceLevel',robustness.EvidenceLevel);
        disp(checks);
        end
    end
end
