classdef AeropendulumStepSetup
    % Shared calibration loading and fixed-step setup for plant workflows.
    methods (Static)
        function [selection, thrustMapFitNewton, thrustMapPath] = prepare(cfg, plantRoot)
            thrustStandRoot = fullfile(fileparts(plantRoot), "thrust_stand");
            thrustMapPath = fullfile(thrustStandRoot,"static_thrust_map.mat");
            if ~isfile(thrustMapPath)
                error("AeropendulumStep:MissingThrustMap", ...
                    "Run the thrust-stand calibration to create static_thrust_map.mat before selecting a step.");
            end
            artifact = load(thrustMapPath, "thrustMapFitNewton");
            thrustMapFitNewton = artifact.thrustMapFitNewton;
            % Automatic energy-bounded selection is disabled for this experiment.
            % selection = AeropendulumStepSafety.select_step(cfg, thrustMapFitNewton);
            selection = struct('CommandUs',1130, ...
                'BaselineCommandUs',signals.ActuatorInput.lower_limit(cfg.actuators), ...
                'Method',"Fixed command");

            limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
            if size(limits, 1) ~= 1 || selection.CommandUs <= limits(1, 1) || ...
                    selection.CommandUs > limits(1, 2)
                error("AeropendulumStep:InvalidStepCommand", ...
                    "The selected step requires one actuator and must be above baseline within its configured limits.");
            end
            fprintf('Fixed step: %.0f us (automatic safe-step selection disabled).\n',selection.CommandUs);
        end
    end
end
