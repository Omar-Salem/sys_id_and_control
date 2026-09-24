classdef LinearControllerTuner
    methods
        function result = run(obj, modelFit, systemDynamics, tuning)
        fprintf("Linear controller tuning: loading selected plant...\n");
        obj.validate_siso_model(modelFit.BestModel);
        plant = tf(modelFit.BestModel);
        tuningTarget = obj.make_tuning_target(systemDynamics, tuning);

        fprintf("Linear controller tuning: target crossover %.2f rad/s (%.2f Hz)\n", ...
            tuningTarget.CrossoverRadPerSecond, ...
            tuningTarget.BandwidthHz);
        pidController = pidtune(plant, "PIDF", tuningTarget.CrossoverRadPerSecond);
        loop = ss(series(pidController, plant));

        result = struct( ...
            "Plant", plant, ...
            "PidController", pidController, ...
            "Loop", loop, ...
            "TuningTarget", tuningTarget);

        fprintf("Linear controller tuning: plotting diagnostics...\n");
        obj.plot_controller_diagnostics(loop);
        end
    end

    methods (Access = private)
        function tuningTarget = make_tuning_target(obj, systemDynamics, tuning)
        bandwidthHz = obj.representative_bandwidth_hz(systemDynamics.BandwidthHz);
        tuningTarget = struct( ...
            "PlantBandwidthHz", bandwidthHz, ...
            "BandwidthRatio", tuning.closedLoopBandwidthToPlantBandwidthRatio, ...
            "BandwidthHz", ...
            bandwidthHz * tuning.closedLoopBandwidthToPlantBandwidthRatio, ...
            "CrossoverRadPerSecond", ...
            2 * pi * bandwidthHz * ...
            tuning.closedLoopBandwidthToPlantBandwidthRatio);
        end

        function validate_siso_model(~, model)
        [outputCount, inputCount] = size(ss(model));
        if outputCount == 1 && inputCount == 1
            return
        end

        error("LinearControllerTuner:MimoPlantUnsupported", ...
            "Linear PIDF tuning supports SISO plants only; selected model has %.0f outputs and %.0f inputs.", ...
            outputCount, ...
            inputCount);
        end

        function bandwidthHz = representative_bandwidth_hz(~, bandwidthHz)
        bandwidthHz = bandwidthHz(:);
        bandwidthHz = bandwidthHz(isfinite(bandwidthHz) & bandwidthHz > 0);

        if ~isempty(bandwidthHz)
            bandwidthHz = max(bandwidthHz);
            return
        end

        error("LinearControllerTuner:InvalidBandwidth", ...
            "System dynamics bandwidth must contain at least one finite positive value.");
        end

        function plot_controller_diagnostics(obj, loop)
        loopStateSpace = ss(loop);
        unityFeedback = obj.make_unity_feedback_model(loopStateSpace);
        closedLoop = feedback(loopStateSpace, unityFeedback);
        sensitivity = feedback(unityFeedback, loopStateSpace);
        complementarySensitivity = feedback(loopStateSpace, unityFeedback);

        figure(Name="Controller Open-Loop Bode Margin", NumberTitle="off");
        margin(loopStateSpace);
        grid on;
        title("Controller Open-Loop Bode Margin");

        figure(Name="Controller Open-Loop Nyquist Plot", NumberTitle="off");
        nyquist(loopStateSpace);
        grid on;
        title("Controller Open-Loop Nyquist Plot");

        figure(Name="Closed-Loop Step Response", NumberTitle="off");
        step(closedLoop);
        grid on;
        title("Closed-Loop Step Response");

        figure(Name="Sensitivity Functions", NumberTitle="off");
        bode(sensitivity, complementarySensitivity);
        grid on;
        title("Sensitivity Functions");
        legend("S = 1/(1+L)", "T = L/(1+L)", "Location", "best");
        end

        function unityFeedback = make_unity_feedback_model(~, loopStateSpace)
        if loopStateSpace.Ts == 0
            unityFeedback = ss([], [], [], 1);
            return
        end

        unityFeedback = ss([], [], [], 1, loopStateSpace.Ts);
        end
    end
end
