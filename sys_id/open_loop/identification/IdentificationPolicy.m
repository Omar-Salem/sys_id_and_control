classdef (Abstract) IdentificationPolicy < RepeatabilityPolicy
    methods (Abstract)
        profile = plan(obj, cfg, protocol, systemDynamics)
        operatingInputBounds = operating_envelope_limits(obj, cfg, systemDynamics)
    end

    methods
        function output = prepare_output(~,output)
        end

        function name = profile_name(~)
        name = "IDENTIFICATION CHIRP";
        end

        function description = profile_description(~)
        description = "Repeated identification chirp within the identification operating bounds, with the same duration and preparation.";
        end

        function input = preparation_input(~,~,~)
        input = zeros(0,1);
        end

        function seconds = repeatability_duration_seconds(obj,cfg,timing)
        seconds = repeatability_duration_seconds@RepeatabilityPolicy(obj,cfg,timing) + ...
            numel(obj.preparation_input(cfg,timing))/cfg.mcu.sampleRateHz;
        end

        function input = active_input(obj,cfg,time,timing,sampleRateHz)
        preparation = obj.preparation_input(cfg,timing);
        count = numel(time)-numel(preparation);
        excitationTime = (0:count-1).'/sampleRateHz;
        commands = signals.IdentificationInput.build_validation_commands(cfg.actuators, ...
            timing.FrequencyReferenceHz,count/sampleRateHz,excitationTime,1,1, ...
            obj.operating_envelope_limits(cfg,timing));
        input = [preparation;commands{1}];
        end

        function extrapolationInputBounds = extrapolation_envelope_limits(~, cfg, ~)
        extrapolationInputBounds = signals.ActuatorInput.configured_input_limits( ...
            cfg.actuators);
        end
    end
end
