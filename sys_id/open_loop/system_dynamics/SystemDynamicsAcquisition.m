classdef SystemDynamicsAcquisition
    properties (Access = private)
        Config
        Protocol
    end

    methods
        function obj = SystemDynamicsAcquisition(cfg, protocol)
        arguments
            cfg
            protocol
        end

        obj.Config = cfg;
        obj.Protocol = protocol;
        end

        function dataset = run_candidate(obj, plan, candidateIndex)
        SystemDynamicsAcquisition.validate_candidate_index(plan, candidateIndex);
        candidate = plan.Candidates(candidateIndex);
        rawRun = acquisition.RunAcquisition.acquire_validated_run( ...
            obj.Config, ...
            obj.Protocol, ...
            candidate.InputVector, ...
            candidate.Name);
        acquisition.RunValidator.validate_finite_vector( ...
            rawRun.y, ...
            "y", ...
            candidate.Name);
        dataset = candidate;
        dataset.RawRun = rawRun;
        end
    end

    methods (Static, Access = private)
        function validate_candidate_index(plan, candidateIndex)
        if isnumeric(candidateIndex) && isscalar(candidateIndex) && ...
                isfinite(candidateIndex) && candidateIndex == round(candidateIndex) && ...
                candidateIndex >= 1 && candidateIndex <= plan.CandidateCount
            return
        end

        error("SystemDynamics:InvalidCandidateIndex", ...
            "System dynamics candidate index must be an integer inside the planned candidate range.");
        end
    end
end
