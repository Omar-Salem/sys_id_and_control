classdef AeropendulumDynamicsIdentification
    methods
        function result = run(~, cfg, protocol, selection, artifactPath)
            ringdownPath = artifactPath;
            planner = SystemDynamicsPlanner( ...
                AeropendulumSystemDynamicsInputPolicy(selection.CommandUs), cfg, protocol);
            passivePlan = planner.run();
            input("Let the arm settle at hanging rest. Press Enter for the identification step and decay: ", "s");
            passiveStep = passivePlan.Candidates(1);
            fullRun = acquisition.RunAcquisition.acquire_raw_run( ...
                cfg, protocol, passiveStep.InputVector, "aeropendulum passive-identification step");
            save(ringdownPath, "fullRun", "cfg", "selection", "passiveStep");
            ringdownAcquisition = AeropendulumRingdownAcquisition(cfg, protocol, ringdownPath);
            [decayRun, passiveDynamics] = ringdownAcquisition.run();
            validateattributes(passiveDynamics.gravityGainEstimate, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            validateattributes(passiveDynamics.dampingEstimate, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});

            result = struct('PassiveDynamics', passiveDynamics, 'StepRun', fullRun, ...
                'DecayRun', decayRun, 'ArtifactPath', ringdownPath);
        end
    end
end
