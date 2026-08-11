classdef LinearControllerTuner
    methods
        function result = run(obj, modelFit)
        fprintf("Linear controller tuning: loading selected plant...\n");
        plant = tf(modelFit.BestModel);

        fprintf("Linear controller tuning: tuning PIDF controller...\n");
        pidController = pidtune(plant, "PIDF");
        loop = series(pidController, plant);

        result = struct( ...
            "Plant", plant, ...
            "PidController", pidController, ...
            "Loop", loop);

        fprintf("Linear controller tuning: plotting diagnostics...\n");
        obj.plot_controller_diagnostics(loop);
        end
    end

    methods (Access = private)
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
