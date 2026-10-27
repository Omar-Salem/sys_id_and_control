classdef AeropendulumStepSetup
    % Shared calibration loading and bounded-step setup for plant workflows.
    methods (Static)
        function [selection, thrustMapFitNewton, thrustMapPath] = prepare(cfg, plantRoot)
            thrustStandRoot = fullfile(fileparts(plantRoot), "thrust_stand");
            files = dir(fullfile(thrustStandRoot, "thrust_stand_static_map_*.mat"));
            if isempty(files)
                error("AeropendulumStep:MissingThrustMap", ...
                    "Run the thrust-stand static-map calibration before selecting a step.");
            end
            [~, latestIndex] = max([files.datenum]);
            thrustMapPath = fullfile(files(latestIndex).folder, files(latestIndex).name);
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
