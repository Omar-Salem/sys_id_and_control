classdef DcMotorVelocityIdentificationPolicy < IdentificationPolicy
    methods
        function percent = maximum_deviation_percent(~)
        percent = 5.5;
        end

        function command = reset_command(~,~)
        command = 0;
        end

        function assessment = assess_candidate(obj,model,~,~)
        assessment = obj.assess_model(model);
        end

        function policy = deadzone_policy(~)
        policy = DcMotorVelocityDeadzonePolicy();
        end

        function identification = prepare_identification(~, identification, ~)
        end

        function complexity = model_complexity(~, model)
        complexity = model_fitting.ModelFitMetrics.model_complexity(model);
        end

        function value = training_bic(~, model)
        value = model_fitting.ModelFitMetrics.information_criterion(model, "BIC");
        end

        function profile = plan(obj, cfg, protocol, dynamics)
        minimumSamples = dynamics.FitLimits.MinimumTauSamples;
        assert(min(dynamics.Tau)*cfg.mcu.sampleRateHz >= minimumSamples, 'Identification:TauUnderSampled', ...
            'Fitted motor time constant must span at least %d samples.', minimumSamples);
        design = struct('FrequencyReferenceHz', max(dynamics.BandwidthHz), ...
            'TransitionTimeSeconds', max(dynamics.Tau), ...
            'DurationSeconds', signals.IdentificationInput.identification_phase_duration_seconds(max(dynamics.BandwidthHz)), ...
            'MaximumDelaySeconds', dynamics.SettlingTime);
        profile = IdentificationDataAcquirer.build_identification_profile(cfg, protocol, design, ...
            obj.operating_envelope_limits(cfg, dynamics), obj.extrapolation_envelope_limits(cfg, dynamics));
        end

        function result = discover_order(~, training)
        result = DataRichnessAnalysis().discover_stable_order(training);
        end

        function model = estimate_transfer_function(~, training, poleCount, numeratorOrder, inputDelay)
        model = tfest(training, poleCount, numeratorOrder, inputDelay, ...
            "Ts", training.Ts{1}, "Feedthrough", inputDelay > 0);
        end

        function model = estimate_arx(~, training, orderSpec)
        model = arx(training, orderSpec);
        end

        function model = estimate_state_space(~, training, modelOrder, inputDelay)
        options = ssestOptions("Display", "off", "EnforceStability", true);
        model = ssest(training, modelOrder, "Feedthrough", inputDelay > 0, ...
            "InputDelay", inputDelay, "Ts", training.Ts{1}, options);
        end

        function assessment = assess_model(~, model)
        assessment = model_fitting.ModelFitMetrics.assess_integrator_structure(model, 0);
        end

        function target = controller_target(~, dynamics, tuning)
        referenceHz = max(dynamics.BandwidthHz);
        target = struct('FrequencyReferenceHz', referenceHz, ...
            'BandwidthRatio', tuning.closedLoopBandwidthToPlantBandwidthRatio, ...
            'BandwidthHz', referenceHz * tuning.closedLoopBandwidthToPlantBandwidthRatio, ...
            'CrossoverRadPerSecond', 2*pi*referenceHz*tuning.closedLoopBandwidthToPlantBandwidthRatio);
        end

        function operatingInputBounds = operating_envelope_limits(~, cfg, ~)
        inputLower = signals.ActuatorInput.lower_limit(cfg.actuators);
        inputSpan = signals.ActuatorInput.calculate_actuator_input_span(cfg.actuators);
        operatingInputBounds = [ ...
            inputLower + 0.25 * inputSpan, ...
            inputLower + 0.85 * inputSpan];
        end
    end
    methods (Static)
        function policies = validation_policy()
        policies = struct('OutputSanity',OutputSanityAnalysis.validation_policy(@OutputSanityAnalysis.assess_deltas), ...
            'SamplingReferences',@SampleRateAudit.settling_references, ...
            'RepeatabilityTiming',@RepeatabilityAnalysis.settling_timing, ...
            'SystemDynamicsInput',@(cfg,protocol) DcMotorVelocitySystemDynamicsInputPolicy().plan(cfg,protocol), ...
            'Fitter',@(~,dataset) FopdtStepResponseFitter().run(dataset),'NoiseProfile',NoiseProfileAnalysis.validation_policy(NoiseProfilePolicy()), ...
            'RepeatabilityRequired',@(~) true, ...
            'PoweredRepeatability',@(~,~,~) [], ...
            'Repeatability',@(~,~,~) DcMotorVelocityIdentificationPolicy(),'OutputRange',OutputRangeAnalysis.validation_policy(OutputRangePolicy()), ...
            'ValidateCapture',@(~,~,~) []);
        end
    end
end
