function systemDynamics = run_system_dynamics_experiment(inputPolicy, cfg, protocol)
planner = SystemDynamicsPlanner(inputPolicy, cfg, protocol);
acquisition = SystemDynamicsAcquisition(cfg, protocol);
analysis = SystemDynamicsAnalysis(cfg);
plan = planner.run();

for candidateIndex = 1:plan.CandidateCount
    dataset = acquisition.run_candidate(plan, candidateIndex);

    try
        systemDynamics = analysis.run(dataset);
        return
    catch fitError
        if candidateIndex < plan.CandidateCount && ...
                SystemDynamicsAnalysis.is_retryable_fit_error(fitError)
            fprintf( ...
                "System dynamics step %.0f failed (%s); trying next candidate.\n", ...
                dataset.StepCommand, ...
                fitError.identifier);
            continue
        end

        rethrow(fitError);
    end
end

error("SystemDynamics:NoCandidateFit", ...
    "System dynamics acquisition ended without a successful candidate fit.");
end
