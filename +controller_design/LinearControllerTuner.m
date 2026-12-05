classdef LinearControllerTuner
    methods
        function result = run(obj, modelFit, tuningTarget)
        fprintf("Linear controller tuning: loading selected plant...\n");
        obj.validate_siso_model(modelFit.BestModel);
        plant = tf(modelFit.BestModel);
        validateattributes(tuningTarget.CrossoverRadPerSecond, {'numeric'}, {'scalar','real','finite','positive'});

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

        function plot_controller_diagnostics(~, loop)
        loopStateSpace = ss(loop);
        feedbackModels = loopsens(loopStateSpace, 1);
        closedLoop = feedbackModels.To;
        sensitivity = feedbackModels.So;
        complementarySensitivity = feedbackModels.To;

        figure(Name="Controller Open-Loop Bode Margin", NumberTitle="off");
        margin(loopStateSpace);
        grid on;
        title("Controller Open-Loop Bode Margin");

        figure(Name="Controller Open-Loop Nyquist Plot", NumberTitle="off");
        nyquistChart = nyquistplot(loopStateSpace);
        criticalPoint = -1;
        viewRadius = 2 * abs(criticalPoint);
        nyquistChart.XLimits = criticalPoint + [-viewRadius,viewRadius];
        nyquistChart.YLimits = [-viewRadius,viewRadius];
        grid on;
        nyquistChart.Title.String = "Controller Open-Loop Nyquist Plot" + newline + ...
            "Close-up around critical point (-1, 0)";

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
    end
end
