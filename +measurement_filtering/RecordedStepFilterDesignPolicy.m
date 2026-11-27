classdef RecordedStepFilterDesignPolicy < measurement_filtering.MeasurementFilterDesignPolicy
    % Replay a recorded step on its frozen operational steady interval.
    properties (Access = private)
        Config
        Dynamics
        Capture
        RawColumn
        OperationalAssessment
    end
    methods
        function obj = RecordedStepFilterDesignPolicy(cfg, dynamics, noise, rawColumn)
        assert(isempty(rawColumn) || (isscalar(rawColumn) && rawColumn>=1 && ...
            rawColumn<=numel(cfg.outputs) && cfg.outputs(rawColumn).signalRole==config.OutputSignalRole.Diagnostic), ...
            'FilterReplay:DiagnosticSourceRequired','Filter replay requires a diagnostic source channel.');
        obj.Config = cfg;
        obj.RawColumn=rawColumn;
        obj.Dynamics = dynamics;
        obj.Capture = noise.FreeCapture;
        baseline = NoiseProfileAnalysis.analyze_captures(cfg, dynamics, obj.Capture);
        obj.Capture.SteadyIndices = baseline.SteadyIndices;
        baseline.Checks.SteadyStateEstablished = baseline.SteadyState.Established;
        obj.OperationalAssessment = obj.normalize(baseline);
        end

        function evidence = prepare(obj)
        column = obj.RawColumn;
        output = [];
        if ~isempty(column) && size(obj.Capture.RawRun.y, 2) >= column
            output = double(obj.Capture.RawRun.y(:, column));
        end
        evidence = struct('RawOutput', output, 'Assessment', obj.OperationalAssessment, ...
            'Description', "recorded free-step range");
        end

        function assessment = assess(obj, output)
        capture = obj.Capture;
        capture.RawRun.y(:, 1) = output;
        assessment = obj.normalize(NoiseProfileAnalysis.analyze_captures( ...
            obj.Config, obj.Dynamics, capture));
        end
    end
    methods (Access = private)
        function result = normalize(obj, assessment)
        result = assessment;
        result.WindowSummary = assessment.FreeWindowSummary(assessment.FreeWindowSummary.UsedForSteadyNoise, :);
        result.WindowsResolved = false;
        if isempty(result.WindowSummary)
            result.WindowSummary = table(zeros(0, 1), zeros(0, 1), ...
                'VariableNames', {'RmsNoise', 'InBandRmsNoise'});
        else
            result.WindowsResolved = assessment.SteadyState.Established && ...
                height(result.WindowSummary) >= obj.Config.validation.noiseProfile.steadyWindow.minimumConsecutiveWindows && ...
                all(result.WindowSummary.SpectralBandResolved);
            result.WindowSummary.InBandRmsNoise = result.WindowSummary.InBandRms;
        end
        result.Spectrum = assessment.Off.Spectrum;
        if ~isempty(assessment.Free)
            result.Spectrum = assessment.Free.Spectrum;
        end
        end
    end
end
