classdef SystemDynamicsAcquisition
    properties (Access = private)
        Config
        Protocol
        AcquireRun
    end

    methods
        function obj = SystemDynamicsAcquisition(cfg, protocol, acquireRun)
        arguments
            cfg
            protocol
            acquireRun (1, 1) function_handle = @acquisition.RunAcquisition.acquire_raw_run
        end

        obj.Config = cfg;
        obj.Protocol = protocol;
        obj.AcquireRun = acquireRun;
        end

        function dataset = run_candidate(obj, plan, candidateIndex)
        SystemDynamicsAcquisition.validate_candidate_index(plan, candidateIndex);
        candidate = plan.Candidates(candidateIndex);
        rawRun = obj.AcquireRun( ...
            obj.Config, ...
            obj.Protocol, ...
            candidate.InputVector, ...
            candidate.Name);
        acquisition.RunValidator.validate_output_sanity( ...
            rawRun, candidate.Name, obj.Config.validation.outputSanity);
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
