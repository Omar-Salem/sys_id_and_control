classdef AeropendulumStepSetup
    % Shared calibration loading and bounded-step setup for plant workflows.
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
            selection = AeropendulumStepSafety.select_step(cfg, thrustMapFitNewton);

            limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
            if size(limits, 1) ~= 1 || selection.CommandUs <= limits(1, 1) || ...
                    selection.CommandUs > limits(1, 2)
                error("AeropendulumStep:InvalidStepCommand", ...
                    "The selected step requires one actuator and must be above baseline within its configured limits.");
            end
            fprintf('Energy-bounded step: %.0f us; thrust allowance %.0f%%; energy reserve %.0f%%.\n', ...
                selection.CommandUs, 100 * selection.ThrustMapRelativeUncertainty, ...
                100 * selection.EnergyReserveFraction);
        end
    end
end
