classdef LinearControllerTuner
    methods
        function result = run(obj, modelFit, systemDynamics, tuning)
        fprintf("Linear controller tuning: loading selected plant...\n");
        plant = tf(modelFit.BestModel);
        tuningTarget = obj.make_tuning_target(systemDynamics, tuning);

        fprintf("Linear controller tuning: target crossover %.2f rad/s (%.2f Hz)\n", ...
            tuningTarget.CrossoverRadPerSecond, ...
            tuningTarget.BandwidthHz);
        pidController = pidtune(plant, "PIDF", tuningTarget.CrossoverRadPerSecond);
        loop = series(pidController, plant);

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
        function tuningTarget = make_tuning_target(~, systemDynamics, tuning)
        tuningTarget = struct( ...
            "PlantBandwidthHz", systemDynamics.BandwidthHz, ...
            "BandwidthRatio", tuning.closedLoopBandwidthToPlantBandwidthRatio, ...
            "BandwidthHz", ...
            systemDynamics.BandwidthHz * tuning.closedLoopBandwidthToPlantBandwidthRatio, ...
            "CrossoverRadPerSecond", ...
            2 * pi * systemDynamics.BandwidthHz * ...
            tuning.closedLoopBandwidthToPlantBandwidthRatio);
        end

        function plot_controller_diagnostics(~, loop)
        closedLoop = feedback(loop, 1);
        sensitivity = feedback(1, loop);
        complementarySensitivity = feedback(loop, 1);

        figure(Name="Controller Open-Loop Bode Margin", NumberTitle="off");
        margin(loop);
        grid on;
        title("Controller Open-Loop Bode Margin");

        figure(Name="Controller Open-Loop Nyquist Plot", NumberTitle="off");
        nyquist(loop);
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
    end
end
