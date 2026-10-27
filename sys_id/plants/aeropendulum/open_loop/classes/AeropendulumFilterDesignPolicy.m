classdef AeropendulumFilterDesignPolicy < measurement_filtering.MeasurementFilterDesignPolicy
    % Pendulum channel selection and fixed free-step steady-window replay.
    properties (Access = private)
        Config
        Dynamics
        Capture
        OperationalAssessment
    end
    methods
        function obj = AeropendulumFilterDesignPolicy(cfg, dynamics, noise)
        obj.Config = cfg;
        obj.Dynamics = dynamics;
        obj.Capture = noise.FreeCapture;
        baseline = AeropendulumNoiseProfileAnalysis.analyze_captures(cfg, dynamics, obj.Capture);
        obj.Capture.SteadyIndices = baseline.SteadyIndices;
        baseline.Checks.SteadyStateEstablished = baseline.SteadyState.Established;
        obj.OperationalAssessment = obj.normalize(baseline);
        end

        function evidence = prepare(obj)
        column = find(string({obj.Config.outputs.name}) == "rawPitchAngle", 1);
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
        assessment = obj.normalize(AeropendulumNoiseProfileAnalysis.analyze_captures( ...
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
            result.WindowSummary.RmsNoise = result.WindowSummary.RmsNoiseRadians;
            result.WindowSummary.InBandRmsNoise = result.WindowSummary.InBandRmsRadians;
        end
        result.Spectrum = assessment.Off.Spectrum;
        if ~isempty(assessment.Free)
            result.Spectrum = assessment.Free.Spectrum;
        end
        end
    end
end
