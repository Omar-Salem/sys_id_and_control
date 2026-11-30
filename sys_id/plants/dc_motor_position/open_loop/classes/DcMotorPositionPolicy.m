classdef DcMotorPositionPolicy < DcMotorVelocityIdentificationPolicy
    properties (Access = private)
        Dynamics
    end

    methods
        function obj = DcMotorPositionPolicy(dynamics)
        obj.Dynamics = dynamics;
        end

        function profile = plan(obj, cfg, protocol, dynamics)
        design = struct('FrequencyReferenceHz', dynamics.FrequencyReferenceHz, ...
            'TransitionTimeSeconds', dynamics.Tau, ...
            'DurationSeconds', signals.IdentificationInput.identification_phase_duration_seconds(dynamics.FrequencyReferenceHz), ...
            'MaximumDelaySeconds', dynamics.TransientDecaySeconds);
        bounds = obj.operating_envelope_limits(cfg, dynamics);
        profile = IdentificationDataAcquirer.build_identification_profile(cfg, protocol, design, ...
            bounds, signals.ActuatorInput.configured_input_limits(cfg.actuators));
        recoveryCount = ceil(dynamics.TransientDecaySeconds / profile.SampleTimeSeconds);
        for dataset = 1:numel(profile.DataSets)
            inputs = profile.DataSets(dataset).InputCommands;
            for run = 1:numel(inputs)
                pulse = inputs{run};
                % Exact quantized command balance limits net travel; the final
                % motor-off segment covers velocity decay, not angle settling.
                inputs{run} = [zeros(recoveryCount,1,'like',pulse); pulse; ...
                    -flipud(pulse); zeros(recoveryCount,1,'like',pulse)];
            end
            profile.DataSets(dataset).InputCommands = inputs;
            profile.DataSets(dataset).PlotTitle = profile.DataSets(dataset).Name + ...
                ": balanced reversing position excitation";
        end
        profile.PhaseDurationSeconds = size(inputs{1},1) * profile.SampleTimeSeconds;
        end

        function bounds = operating_envelope_limits(~, cfg, ~)
        bounds = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        end

        function identification = prepare_identification(~, identification)
        offsets = cell(numel(identification.DataSets),1);
        for dataset = 1:numel(identification.DataSets)
            data = identification.DataSets(dataset).IdData;
            outputs = data.OutputData;
            offsets{dataset} = cellfun(@(y) y(1,:), outputs, 'UniformOutput', false);
            data.OutputData = cellfun(@(y) y-y(1,:), outputs, 'UniformOutput', false);
            identification.DataSets(dataset).IdData = data;
        end
        identification.Training = identification.DataSets(1).IdData;
        identification.Validation = identification.DataSets(2).IdData;
        identification.Extrapolation = identification.DataSets(3).IdData;
        fprintf('Position models subtract each run''s first filtered angle; startup-relative measured samples are retained.\n');
        identification.Coordinates = struct('OutputOffsets', {offsets}, ...
            'Description', "Models use filtered angle relative to each run's first sample; OutputSamples retains startup-relative measurements.");
        end

        function result = discover_order(obj, training)
        discovery = n4sid(training, 'best', 'Feedthrough', false, ...
            n4sidOptions('Display','off','EnforceStability',false));
        minimumOrder = order(obj.Dynamics.Model);
        maximumOrder = max(minimumOrder, order(discovery));
        result = struct('CandidateOrders', (minimumOrder:maximumOrder).', ...
            'OrderDiscoveryModel', discovery, 'OriginalOrder', order(discovery), ...
            'OrderSelectionReason', "Full-angle N4SID order exploration; the declared position integrator is retained in every fitted family.");
        fprintf('Position candidate orders: %s (one required integrator).\n', mat2str(result.CandidateOrders.'));
        end

        function model = estimate_transfer_function(obj, training, poleCount, numeratorOrder, inputDelay)
        numeratorOrder = min(numeratorOrder, poleCount-1);
        tau = obj.Dynamics.Tau;
        denominator = conv(poly(repmat(-1/tau,1,poleCount-1)), [1 0]);
        numerator = obj.Dynamics.VelocityGain/tau^(poleCount-1-numeratorOrder) * ...
            poly(repmat(-1/tau,1,numeratorOrder));
        initial = idtf(numerator, denominator, 'Ts', 0, ...
            'IODelay', inputDelay * training.Ts{1});
        initial.Structure.Numerator.Free = true(size(numerator));
        initial.Structure.Denominator.Free = [false, true(1,poleCount-1), false];
        initial.Structure.IODelay.Free = false;
        fitted = tfest(training, initial, tfestOptions('Display','off', ...
            'EnforceStability',false,'InitialCondition','estimate'));
        independentCount = nparams(fitted, 'free');
        bic = model_fitting.ModelFitMetrics.information_criterion(fitted, "BIC");
        model = c2d(fitted, training.Ts{1}, 'zoh');
        model.UserData = struct('IndependentParameterCount', independentCount, 'TrainingBIC', bic);
        end

        function model = estimate_arx(~, training, orderSpec)
        na = orderSpec(1); nb = orderSpec(2); nk = orderSpec(3);
        inputs = training.InputData; outputs = training.OutputData;
        blocks = cell(numel(inputs),1); responses = blocks;
        for run = 1:numel(inputs)
            u = inputs{run}; y = outputs{run};
            rows = (max(na,nk+nb-1)+1:numel(y)).';
            blocks{run} = [-y(rows-(1:na)), u(rows-(nk+(0:nb-1)))];
            responses{run} = y(rows);
        end
        regressors = vertcat(blocks{:}); response = vertcat(responses{:});
        constraint = [ones(1,na), zeros(1,nb)];
        independentCount = na-1+nb;
        assert(rank(regressors*null(constraint))==independentCount, 'PositionFit:RankDeficientArx', ...
            'Recorded filtered angle and commands do not resolve the constrained ARX parameters.');
        [coefficients,~,~,exitflag] = lsqlin(regressors, response, [], [], constraint, -1, [], [], [], ...
            optimoptions('lsqlin','Display','off'));
        assert(exitflag>0, 'PositionFit:ArxNotConverged', 'Constrained ARX estimation did not converge.');
        denominator = [1; coefficients(1:na)].';
        denominator(end) = -sum(denominator(1:end-1));
        numerator = [zeros(1,nk), coefficients(na+(1:nb)).'];
        errors = response-regressors*coefficients;
        loss = mean(errors.^2);
        assert(loss>0 && numel(response)>independentCount, 'PositionFit:UnresolvedRegression', ...
            'Recorded angle data must resolve the constrained ARX coefficients and residual variance.');
        model = idpoly(denominator,numerator,1,1,1,loss,training.Ts{1});
        model.Structure.A.Free(end) = false; % Dependent coefficient enforcing A(1)=0.
        logLikelihood = -numel(response)/2*(log(2*pi)+1+log(loss));
        [~, bic] = aicbic(logLikelihood, independentCount+1, numel(response));
        model.UserData = struct('IndependentParameterCount', independentCount, 'TrainingBIC', bic);
        end

        function model = estimate_state_space(obj, training, modelOrder, inputDelay)
        sampleTime = training.Ts{1}; tau = obj.Dynamics.Tau;
        retention = exp(-sampleTime/tau);
        velocityOrder = modelOrder-1;
        polynomial = poly(repmat(retention,1,velocityOrder));
        transient = zeros(velocityOrder);
        transient(1:velocityOrder-1,2:velocityOrder) = eye(velocityOrder-1);
        transient(end,:) = -fliplr(polynomial(2:end));
        A = [transient, zeros(velocityOrder,1); 1, zeros(1,velocityOrder-1), 1];
        B = zeros(modelOrder,1);
        B(end-1) = obj.Dynamics.VelocityGain*tau*(1-retention)^2;
        B(end) = obj.Dynamics.VelocityGain*(sampleTime-tau*(1-retention));
        initial = idss(A,B,[zeros(1,velocityOrder),1],0,zeros(modelOrder,1),zeros(modelOrder,1),sampleTime);
        initial.InputDelay = inputDelay;
        initial.Structure.A.Free = false(modelOrder);
        initial.Structure.A.Free(velocityOrder,1:velocityOrder) = true;
        initial.Structure.B.Free = true(modelOrder,1);
        initial.Structure.C.Free = false(1,modelOrder);
        initial.Structure.D.Free = false;
        initial.Structure.K.Free = false(modelOrder,1);
        model = ssest(training,initial,ssestOptions('Display','off', ...
            'EnforceStability',false,'InitialState','estimate'));
        model.UserData = struct('IndependentParameterCount', nparams(model,'free'), ...
            'TrainingBIC', model_fitting.ModelFitMetrics.information_criterion(model,"BIC"));
        end

        function complexity = model_complexity(~, model)
        complexity = model_fitting.ModelFitMetrics.model_complexity(model);
        complexity.FreeParameterCount = model.UserData.IndependentParameterCount;
        end

        function value = training_bic(~, model)
        value = model.UserData.TrainingBIC;
        end

        function assessment = assess_model(~, model)
        assessment = model_fitting.ModelFitMetrics.assess_integrator_structure(model, 1);
        end

        function output = prepare_output(~, output)
        output = output-output(1);
        end

        function name = profile_name(~)
        name = "POSITION REVERSING MOTION";
        end

        function description = profile_description(~)
        description = "Balanced reversing excitation; compare filtered angles relative to each run's first active sample.";
        end

        function command = reset_command(~,~)
        command = 0;
        end

        function input = active_input(~,cfg,time,timing,sampleRateHz)
        half = floor(numel(time)/2);
        limits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
        pulse = signals.TwoToneInput.bounded(cfg,time(1:half),timing.FrequencyReferenceHz, ...
            sampleRateHz,limits(1),limits(2));
        input = [pulse; zeros(mod(numel(time),2),1,'like',pulse); -flipud(pulse)];
        end

        function target = controller_target(~, dynamics, tuning)
        ratio = tuning.closedLoopBandwidthToPlantBandwidthRatio;
        target = struct('FrequencyReferenceHz', dynamics.FrequencyReferenceHz, ...
            'BandwidthRatio', ratio, 'BandwidthHz', dynamics.FrequencyReferenceHz*ratio, ...
            'CrossoverRadPerSecond', 2*pi*dynamics.FrequencyReferenceHz*ratio);
        end
    end

    methods (Static)
        function policies = validation_policy()
        policies = struct('OutputSanity',struct('Plan',@DcMotorPositionPolicy.sanity_plan, ...
            'Analyze',@DcMotorPositionPolicy.analyze_sanity,'Report',@DcMotorPositionPolicy.report_sanity), ...
            'SystemDynamicsInput',@DcMotorPositionPolicy.probe_plan, ...
            'Fitter',@DcMotorPositionPolicy.fit_probe, ...
            'SamplingReferences',@DcMotorPositionPolicy.sampling_references, ...
            'RepeatabilityTiming',@DcMotorPositionPolicy.validation_timing, ...
            'NoiseProfile',struct('Plan',@DcMotorPositionPolicy.noise_plan, ...
            'Run',@DcMotorPositionPolicy.measure_noise,'Report',@DcMotorPositionPolicy.report_noise), ...
            'Repeatability',@(~,dynamics,~) DcMotorPositionPolicy(dynamics), ...
            'PoweredRepeatability',@(~,~,~) [],'RepeatabilityRequired',@(~) true, ...
            'OutputRange',struct('Policy',OutputRangePolicy(),'Analysis',@DcMotorPositionRangeAnalysis), ...
            'ValidateCapture',@(~,~,~) []);
        end

        function plan = sanity_plan(cfg)
        probe = DcMotorPositionPolicy.probe_plan(cfg,[]);
        plan = probe.Candidates(1);
        end

        function result = analyze_sanity(cfg,raw)
        y = double(signals.RunData.primary_output(raw));
        u = double(raw.u(:));
        increments = diff(y);
        quantum = 2*pi/cfg.outputs(1).encoder.countsPerRevolution;
        forward = sum(increments(u(1:end-1)>0));
        reverse = -sum(increments(u(1:end-1)<0));
        checks = struct('OutputFinite',all(isfinite(y)), ...
            'MotionResolved',range(y)>=quantum,'ForwardMotion',forward>=quantum, ...
            'ReverseMotion',reverse>=quantum);
        result = struct('Passed',all(structfun(@(value) value,checks)), 'Checks',checks, ...
            'Metrics',struct('ResponseSpan',range(y),'ForwardMotionRadians',forward, ...
            'ReverseMotionRadians',reverse,'EncoderQuantumRadians',quantum), ...
            'RawRun',raw);
        end

        function report_sanity(cfg,outputs,~,results)
        metrics = [results.Metrics];
        disp(table(string({cfg.outputs(outputs).name}).',[results.Passed].', ...
            [metrics.ForwardMotionRadians].',[metrics.ReverseMotionRadians].', ...
            'VariableNames',{'Output','Passed','ForwardMotionRadians','ReverseMotionRadians'}));
        end

        function references = sampling_references(dynamics)
        references = struct('Tau',dynamics.Tau,'InputDelay',dynamics.InputDelay, ...
            'FrequencyReferenceHz',dynamics.FrequencyReferenceHz, ...
            'RiseTimeSeconds',log(9)*dynamics.Tau, ...
            'Interpretation',"Motor transient time constant and 10–90% slope-response rise time; position itself does not settle.");
        end

        function timing = validation_timing(dynamics)
        timing = struct('FrequencyReferenceHz',max([dynamics.FrequencyReferenceHz]), ...
            'RecoverySeconds',max([dynamics.TransientDecaySeconds]));
        end

        function plan = noise_plan(cfg,~,dynamics,~)
        recovery = ceil(dynamics.TransientDecaySeconds*cfg.mcu.sampleRateHz);
        window = NoiseProfilePolicy.window_sample_count(cfg.mcu.sampleRateHz,dynamics.FrequencyReferenceHz);
        plan = struct('InputVector',signals.ActuatorInput.cast_actuator_input_values( ...
            cfg.actuators,zeros(recovery+window,1)), ...
            'AnalysisIndices',recovery+(1:window));
        end

        function result = measure_noise(cfg,protocol,dynamics,readRun)
        plan = DcMotorPositionPolicy.noise_plan(cfg,protocol,dynamics,readRun);
        raw = readRun(cfg,protocol,plan.InputVector,"position motor-off noise");
        acquisition.RunValidator.validate_output_sanity(raw,"position motor-off noise",cfg,1);
        t = signals.RunData.elapsed_time_seconds(raw.t);
        output = double(signals.RunData.primary_output(raw));
        indices = plan.AnalysisIndices;
        window = output(indices);
        stats = NoiseProfileAnalysis.analyze_window(t(indices),window,cfg.mcu.sampleRateHz,dynamics.FrequencyReferenceHz);
        spectrum = stats.Spectrum;
        span = range(dynamics.Output);
        totalRms = rms(window-mean(window));
        settings = cfg.validation.noiseProfile;
        rmsLimit = settings.maximumRmsNoiseToResponseSpanRatio*span;
        inBandLimit = settings.maximumInBandNoiseToResponseSpanRatio*span;
        inBandRms = spectrum.SegmentInBandRms(1);
        checks = struct('OutputFinite',all(isfinite(output)),'ResponseSpanUsable',isfinite(span) && span>0, ...
            'NoiseAmplitudeClean',totalRms<=rmsLimit, ...
            'SpectralBandResolved',spectrum.SpectralBandResolved,'InBandNoiseClean',inBandRms<=inBandLimit);
        result = struct('RawRun',raw,'TimeSeconds',t,'MeasuredOutput',output, ...
            'SegmentStats',stats,'Spectrum',spectrum,'Checks',checks, ...
            'SignalIsClean',all(structfun(@(value) value,checks)), ...
            'Metrics',struct('RmsNoise',totalRms,'RmsLimit',rmsLimit,'InBandRmsNoise',inBandRms, ...
            'InBandRmsLimit',inBandLimit,'DriftSpan',stats.DriftSpan,'ResponseSpan',span));
        end

        function report_noise(~,result,dynamics)
        fprintf('Position motor-off noise: RMS %.4g rad (limit %.4g); drift span %.4g rad; clean=%s.\n', ...
            result.Metrics.RmsNoise,result.Metrics.RmsLimit,result.Metrics.DriftSpan,string(result.SignalIsClean));
        figure('Name','Position motor-off noise spectrum','NumberTitle','off');
        plot(result.Spectrum.FrequencyHz,result.Spectrum.MeanPowerDensity);
        xline(dynamics.FrequencyReferenceHz,'--','Motor transient reference');
        xlabel('Frequency (Hz)'); ylabel('Filtered angle PSD (rad^2/Hz)'); grid on;
        end

        function plan = probe_plan(cfg, ~)
        step = DcMotorVelocitySystemDynamicsInputPolicy().plan(cfg, []);
        candidate = step.Candidates(1);
        fs = cfg.mcu.sampleRateHz;
        baselineCount = round(candidate.InputTiming.StepStartTimeSeconds*fs);
        poweredCount = round(candidate.InputTiming.StepDurationSeconds*fs);
        command = candidate.StepCommand;
        candidate.InputVector = [zeros(baselineCount,1); repmat(command,poweredCount,1); ...
            repmat(-command,poweredCount,1); zeros(baselineCount,1)];
        candidate.InputVector = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators,candidate.InputVector);
        candidate = struct('Name', "position forward/reverse pulse probe", ...
            'InputVector', candidate.InputVector, 'SampleTimeSeconds', candidate.SampleTimeSeconds, ...
            'ExcitationDurationSeconds', candidate.InputTiming.StepDurationSeconds);
        plan = struct('Candidates', candidate, 'CandidateCount', 1);
        end

        function result = fit_probe(cfg, dataset)
        raw = dataset.RawRun;
        y = signals.RunData.primary_output(raw);
        t = signals.RunData.elapsed_time_seconds(raw.t);
        sampleTime = dataset.SampleTimeSeconds;
        data = iddata(y-y(1), double(raw.u), sampleTime);
        data.InterSample = 'zoh';
        % Estimate startup dynamics before reversal. A global angle loss can
        % hide the startup lag by trading it against directional/coast error.
        reverseStart = find(double(raw.u)<0,1,'first');
        assert(~isempty(reverseStart), 'PositionProbe:MissingReversal', ...
            'The recorded position probe must include its reverse pulse.');
        startup = data(1:reverseStart-1);
        initial = idproc('P1DI');
        minimumTransientSamples = 3;
        initial.Structure.Tp1.Minimum = minimumTransientSamples*sampleTime;
        initial.Structure.Tp1.Maximum = dataset.ExcitationDurationSeconds;
        initial.Structure.Td.Maximum = dataset.ExcitationDurationSeconds;
        options = procestOptions('Display','off','Focus','simulation', ...
            'InitialCondition','zero','InputOffset',0,'OutputOffset',0,'DisturbanceModel','none');
        model = procest(startup,initial,options);
        if model.Td == 0
            % As in FopdtStepResponseFitter, condition local uncertainty on
            % the active zero-delay constraint instead of a singular covariance.
            model.Structure.Td.Free = false;
            model = procest(startup,model,options);
        end
        metrics = model_fitting.ModelFitMetrics.evaluate_dataset(data,model,compareOptions('InitialCondition','z'));
        assert(metrics.MinimumFitPercent>=cfg.identification.modelSelection.minimumValidationFitPercent, ...
            'PositionProbe:PoorFit','The measured angle pulse probe failed the configured simulation-fit baseline.');
        assert(model.Tp1>initial.Structure.Tp1.Minimum && model.Tp1<initial.Structure.Tp1.Maximum, ...
            'PositionProbe:UnresolvedTransient','Startup transient %.4g s reached the probe bounds [%.4g, %.4g] s.', ...
            model.Tp1,initial.Structure.Tp1.Minimum,initial.Structure.Tp1.Maximum);
        prediction = compare(data,model,Inf,compareOptions('InitialCondition','z'));
        [parameters, errors] = getpvec(model);
        quantile = norminv((1+StepResponseAnalysis.ConfidenceLevel)/2);
        % P1DI parameters are Kp, Tp1 and Td; integration is fixed by structure.
        lower = parameters-quantile*errors;
        upper = parameters+quantile*errors;
        assert(lower(2)>0 && lower(1)*upper(1)>0 && all(isfinite(upper)), 'PositionProbe:UncertainTransient', ...
            'Recorded position data does not resolve finite gain, transient and delay uncertainty.');
        transientInfo = stepinfo(tf(model.Kp,[model.Tp1 1]));
        result = struct('ModelName',"Integrating motor position (P1DI)",'Model',model, ...
            'EstimationWindow',"Stationary baseline and forward pulse before reversal", ...
            'ConfidenceInterpretation',"Local native parameter intervals; zero-delay fits condition on fixed zero delay. Full reversing record supplies the simulation-fit gate.", ...
            'VelocityGain',model.Kp,'Tau',model.Tp1,'InputDelay',model.Td, ...
            'InputDelayLowerConfidence',max(0,lower(3)), ...
            'InputDelayUpperConfidence',min(dataset.ExcitationDurationSeconds,upper(3)), ...
            'TransientDecaySeconds',model.Td+transientInfo.SettlingTime, ...
            'FrequencyReferenceHz',1/(2*pi*model.Tp1), ...
            'TimeSeconds',t,'Output',y,'FittedOutput',prediction.OutputData+y(1), ...
            'Residual',data.OutputData-prediction.OutputData, ...
            'FitQuality',metrics,'ConfidenceLevel',StepResponseAnalysis.ConfidenceLevel);
        end
    end
end
