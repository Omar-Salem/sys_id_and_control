classdef DcMotorPositionPolicy < DcMotorVelocityIdentificationPolicy
    properties (Access = private)
        Dynamics
    end

    methods
        function bounds = operating_envelope_limits(obj,cfg,dynamics)
        envelope = operating_envelope_limits@DcMotorVelocityIdentificationPolicy(obj,cfg,dynamics);
        magnitude = min(abs(envelope));
        bounds = [-magnitude,magnitude];
        end

        function assessment = assess_candidate(obj,model,validation,minimumFit)
        assessment = obj.assess_model(model);
        if ~assessment.Passed, return; end
        measured = validation.OutputData;
        fits = zeros(numel(measured),1);
        for index = 1:numel(measured)
            run = getexp(validation,index);
            prediction = compare(run,model,Inf,compareOptions('InitialCondition','z'));
            fitted = prediction.OutputData;
            actual = obj.motion_increments(measured{index},run.Ts);
            predicted = obj.motion_increments(fitted,run.Ts);
            fits(index) = 100*(1-norm(actual-predicted)/norm(actual-mean(actual)));
        end
        assessment.MotionIncrementFitPercentByExperiment = fits;
        assessment.Passed = all(isfinite(fits)) && all(fits>=minimumFit);
        assessment.Message = string(sprintf( ...
            'One integrator with stable remaining modes; worst filtered-angle increment fit %.2f%% (required %.2f%%).', ...
            min(fits),minimumFit));
        end

        function policy = deadzone_policy(~)
        policy = DcMotorPositionDeadzonePolicy();
        end

        function obj = DcMotorPositionPolicy(dynamics)
        obj.Dynamics = dynamics;
        end

        function qualification = qualify_repeatability(obj,cfg,report)
        [increments,lag] = obj.motion_increments(report.OutputMatrix,1/cfg.mcu.sampleRateHz);
        qualification = RepeatabilityPolicy.qualify_fit(increments, ...
            cfg.identification.modelSelection.minimumValidationFitPercent);
        qualification.Method = "MotionIncrementRepeatability";
        qualification.IncrementLagSamples = lag;
        qualification.IncrementIntervalSeconds = lag/cfg.mcu.sampleRateHz;
        qualification.Message = "Position motion increments: " + qualification.Message + ...
            string(sprintf(' Interval %.4f s (%d samples).',qualification.IncrementIntervalSeconds,lag));
        end

        function diagnostics = repeatability_diagnostics(~,cfg,result)
        count = numel(result.RawRuns);
        summaries = cell(count,1); phases = summaries; matched = summaries;
        quantum = 2*pi/cfg.outputs(1).encoder.countsPerRevolution;
        for run = 1:count
            [summaries{run},phases{run},matched{run}] = DcMotorPositionPolicy.directional_run( ...
                result.RawRuns{run},run,result.Settings.ResetDurationSeconds,quantum);
        end
        byPhase = vertcat(phases{:});
        matchedCommands = vertcat(matched{:});
        usable = matchedCommands.MatchedSamples>0;
        diagnostics = struct('RunSummary',vertcat(summaries{:}),'ByPhase',byPhase, ...
            'PhaseSummary',groupsummary(byPhase,'Phase',{'mean','std'},'NetTravelRadians'), ...
            'MatchedCommands',matchedCommands, ...
            'MatchedCommandSummary',groupsummary(matchedCommands(usable,:), ...
                {'Phase','MagnitudePwm'},{'mean','std'}, ...
                {'ForwardRateRadPerSec','ReverseRateRadPerSec','RateDifferenceRadPerSec'}), ...
            'WholeAngleQualification',RepeatabilityPolicy.qualify_fit(result.OutputMatrix, ...
                cfg.identification.modelSelection.minimumValidationFitPercent), ...
            'ReversalRecoverySeconds',result.Settings.ResetDurationSeconds, ...
            'Interpretation',"Full-record travel includes motor-off recovery. Matched nominal requested PWM uses the first equal-count intervals per run and phase, normalized by measured duration. Actual conditioned effort is diagnostic appliedPwm. " + ...
                "Detailed tables: Diagnostics.Plant.MatchedCommands and MatchedCommandSummary. " + ...
                "After-recovery is not steady state; these diagnostics do not validate the encoder or change acceptance.");
        diagnostics.Interpretation = diagnostics.Interpretation + ...
            " Whole-angle fit (diagnostic only): " + diagnostics.WholeAngleQualification.Message;
        end

        function profile = plan(obj, cfg, protocol, dynamics)
        design = struct('FrequencyReferenceHz', dynamics.FrequencyReferenceHz, ...
            'TransitionTimeSeconds', dynamics.Tau, ...
            'DurationSeconds', signals.IdentificationInput.identification_phase_duration_seconds(dynamics.FrequencyReferenceHz), ...
            'MaximumDelaySeconds', dynamics.TransientDecaySeconds);
        bounds = obj.operating_envelope_limits(cfg, dynamics);
        profile = IdentificationDataAcquirer.build_identification_profile(cfg, protocol, design, ...
            bounds, signals.ActuatorInput.configured_input_limits(cfg.actuators));
        % A full motion window needs both endpoints, even with fast electrical braking.
        recoveryCount = round(obj.repeatability_recovery_seconds(cfg,[]) / profile.SampleTimeSeconds);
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
        profile.ExcitationStartSample = recoveryCount+1;
        profile.PhaseDurationSeconds = size(inputs{1},1) * profile.SampleTimeSeconds;
        profile.Design.DurationSeconds = profile.PhaseDurationSeconds;
        end

        function identification = prepare_identification(~, identification, deadzone)
        window = deadzone.Timing.MeasureSampleCount;
        stopped = deadzone.Summary.StoppedOutputThreshold;
        for dataset = 1:numel(identification.DataSets)
            group = identification.DataSets(dataset);
            for run = 1:numel(group.OutputSamples)
                command = group.InputSamples{run};
                angle = group.OutputSamples{run}(:,1);
                time = group.TimeSeconds{run};
                assert(numel(angle)>window && all(command(1:window+1)==0) && ...
                    all(command(end-window:end)==0), 'PositionIdentification:InsufficientRecovery', ...
                    '%s run %d must include a complete measured motion window at motor-off before and after excitation.', ...
                    group.Name,run);
                initialRate = (angle(window+1)-angle(1))/(time(window+1)-time(1));
                finalRate = (angle(end)-angle(end-window))/(time(end)-time(end-window));
                assert(abs(initialRate)<=stopped && abs(finalRate)<=stopped, ...
                    'PositionIdentification:MotionNotRecovered', ...
                    '%s run %d has initial/final motor-off motion %.4g / %.4g rad/s (stopped threshold %.4g). Recovery is unresolved; do not fit this capture.', ...
                    group.Name,run,initialRate,finalRate,stopped);
            end
        end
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
        bic = -2*logLikelihood + (independentCount+1)*log(numel(response));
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
        description = "Identification-duration balanced chirp within identification operating bounds; filtered angles relative to each run's first active sample.";
        end

        function seconds = repeatability_duration_seconds(obj,cfg,~)
        seconds = 2*repeatability_duration_seconds@DcMotorVelocityIdentificationPolicy( ...
            obj,cfg,DcMotorPositionPolicy.validation_timing(obj.Dynamics));
        end

        function seconds = repeatability_recovery_seconds(obj,cfg,~)
        recoverySeconds = obj.deadzone_policy().recovery_seconds(obj.Dynamics);
        seconds = (ceil(recoverySeconds*cfg.mcu.sampleRateHz)+1)/cfg.mcu.sampleRateHz;
        end

        function command = reset_command(~,~)
        command = 0;
        end

        function input = active_input(obj,cfg,time,~,sampleRateHz)
        half = floor(numel(time)/2);
        pulse = active_input@DcMotorVelocityIdentificationPolicy(obj,cfg,time(1:half), ...
            DcMotorPositionPolicy.validation_timing(obj.Dynamics),sampleRateHz);
        input = [pulse; -flipud(pulse)];
        end

        function levels = build_input_levels(~,cfg)
        levels = NoiseProfilePolicy().build_input_levels(cfg);
        end

        function references = noise_references(~,dynamics)
        references = struct('RecoverySeconds',dynamics.TransientDecaySeconds, ...
            'FrequencyUpperHz',dynamics.FrequencyUpperConfidenceHz);
        end

        function span = noise_response_span(~,~,dynamics)
        span = range(dynamics.Output);
        end

        function checks = noise_motion_checks(~,cfg,stats,dynamics)
        limit = cfg.validation.noiseProfile.maximumRmsNoiseToResponseSpanRatio*range(dynamics.Output);
        off = [stats.InputLevel]==0;
        checks = struct('MotorOffDriftClean',any(off) && all([stats(off).DriftSpan]<=limit));
        % A linear angle trend represents motion, but curvature must remain
        % visible. Compare the two halves' slopes over the whole window.
        deviation = zeros(numel(stats),1);
        for index = 1:numel(stats)
            output = stats(index).SteadyOutput;
            split = floor(numel(output)/2);
            time = (0:numel(output)-1)'/cfg.mcu.sampleRateHz;
            first = polyfit(time(1:split),output(1:split),1);
            last = polyfit(time(split+1:end),output(split+1:end),1);
            deviation(index) = abs(last(1)-first(1))*range(time);
        end
        checks.MotionRateStable = all(deviation<=limit);
        end

        function report_noise(~,~,result,~)
        disp(struct2table(result.Checks));
        fprintf('Position noise: motor-off and powered holds; linear travel is separated from residual noise, while off drift and changes of motion rate are gated.\n');
        stats = result.SegmentStats;
        disp(table([stats.InputLevel]',[stats.RmsNoise]',[stats.DriftSpan]', ...
            'VariableNames',{'Command','ResidualRmsRadians','ObservedTravelOrDriftRadians'}));
        figure('Name','Position off and powered noise','NumberTitle','off');
        plot(result.Spectrum.FrequencyHz,result.Spectrum.MeanPowerDensity);
        xlabel('Frequency (Hz)'); ylabel('Filtered angle residual PSD (rad^2/Hz)'); grid on;
        end

        function target = controller_target(~, dynamics, tuning)
        ratio = tuning.closedLoopBandwidthToPlantBandwidthRatio;
        target = struct('FrequencyReferenceHz', dynamics.FrequencyReferenceHz, ...
            'BandwidthRatio', ratio, 'BandwidthHz', dynamics.FrequencyReferenceHz*ratio, ...
            'CrossoverRadPerSecond', 2*pi*dynamics.FrequencyReferenceHz*ratio);
        end
    end

    methods (Access=private)
        function [increments,lag] = motion_increments(obj,output,sampleTime)
        lag = max(1,ceil(obj.Dynamics.Tau/sampleTime));
        assert(size(output,1)>lag,'PositionMotion:InsufficientSamples', ...
            'Recorded filtered angles must cover the motor-transient increment interval.');
        increments = output(lag+1:end,:)-output(1:end-lag,:);
        end
    end

    methods (Static, Access=private)
        function [summary,byPhase,matched] = directional_run(raw,run,recoverySeconds,quantum)
        angle = double(signals.RunData.primary_output(raw));
        time = signals.RunData.elapsed_time_seconds(raw.t);
        command = double(raw.u(:));
        direction = sign(command);
        changes = [true;diff(direction)~=0];
        lastChange = cummax((1:numel(command)).'.*changes);
        % The echoed command drove the interval ending at this sample.
        age = time(2:end)-time(max(1,lastChange(2:end)-1));
        command = command(2:end);
        travel = diff(angle); duration = diff(time);
        forward = command>0; reverse = command<0; off = command==0;
        forwardTravel = sum(travel(forward)); reverseTravel = -sum(travel(reverse));
        offTravel = sum(travel(off)); netTravel = angle(end)-angle(1);
        summary = table(run,sum(command.*duration),forwardTravel,reverseTravel,offTravel, ...
            netTravel,netTravel/quantum,'VariableNames',{'Run','CommandImpulseBalancePwmSeconds', ...
            'ForwardTravelRadians','ReverseTravelRadians','MotorOffTravelRadians','NetTravelRadians','NetTravelInEncoderCounts'});
        phaseNames = ["Motor off";"Reversal recovery";"After reversal recovery"];
        masks = {off,~off & age<=recoverySeconds,~off & age>recoverySeconds};
        phaseRows = cell(numel(masks),1); matchedRows = cell(0,1);
        for phase = 1:numel(masks)
            selected = masks{phase};
            phaseRows{phase} = table(run,phaseNames(phase),nnz(selected),sum(duration(selected)), ...
                sum(travel(selected & forward)),-sum(travel(selected & reverse)), ...
                sum(travel(selected & off)),sum(travel(selected)), ...
                'VariableNames',{'Run','Phase','IntervalCount','ObservationSeconds', ...
                'ForwardTravelRadians','ReverseTravelRadians','MotorOffTravelRadians','NetTravelRadians'});
            magnitudes = unique(abs(command(selected & ~off)));
            for magnitude = magnitudes.'
                matchedRows{end+1,1} = DcMotorPositionPolicy.matched_motion( ...
                    run,phaseNames(phase),magnitude,command,travel,duration,selected); %#ok<AGROW>
            end
        end
        byPhase = vertcat(phaseRows{:});
        matched = vertcat(matchedRows{:});
        end

        function row = matched_motion(run,phase,magnitude,command,travel,duration,selected)
        forward = find(selected & command==magnitude);
        reverse = find(selected & command==-magnitude);
        forwardCount = numel(forward); reverseCount = numel(reverse);
        count = min(forwardCount,reverseCount);
        forward = forward(1:count); reverse = reverse(1:count);
        forwardSeconds = sum(duration(forward)); reverseSeconds = sum(duration(reverse));
        forwardTravel = sum(travel(forward)); reverseTravel = -sum(travel(reverse));
        forwardRate = NaN; reverseRate = NaN;
        if count>0
            forwardRate = forwardTravel/forwardSeconds;
            reverseRate = reverseTravel/reverseSeconds;
        end
        row = table(run,phase,magnitude,forwardCount,reverseCount,count, ...
            forwardSeconds,reverseSeconds,forwardTravel,reverseTravel, ...
            forwardRate,reverseRate,forwardRate-reverseRate, ...
            'VariableNames',{'Run','Phase','MagnitudePwm','ForwardAvailableSamples', ...
            'ReverseAvailableSamples','MatchedSamples','ForwardObservationSeconds', ...
            'ReverseObservationSeconds','ForwardTravelRadians','ReverseTravelRadians', ...
            'ForwardRateRadPerSec','ReverseRateRadPerSec','RateDifferenceRadPerSec'});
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
            'NoiseProfile',NoiseProfileAnalysis.validation_policy(DcMotorPositionPolicy([])), ...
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
        poweredDecay = model.Td+transientInfo.SettlingTime;
        motorOffStart = find(double(raw.u)~=0,1,'last')+1;
        assert(~isempty(motorOffStart) && motorOffStart<=numel(y), 'PositionProbe:UnresolvedRecovery', ...
            'The probe must contain a motor-off tail after powered motion.');
        motorOff = y(motorOffStart:end);
        motorOffTime = t(motorOffStart:end)-t(motorOffStart);
        terminalWindow = ceil(poweredDecay/sampleTime)+1;
        assert(numel(motorOff)>=terminalWindow, 'PositionProbe:UnresolvedRecovery', ...
            'The probe must retain a motor-off tail long enough to resolve stopped motion.');
        terminal = motorOff(end-terminalWindow+1:end);
        quantum = 2*pi/cfg.outputs(1).encoder.countsPerRevolution;
        assert(range(terminal)<=quantum, 'PositionProbe:UnresolvedRecovery', ...
            'The filtered angle is still moving at the end of the motor-off probe; recovery is unresolved.');
        lastMotion = find(abs(motorOff-median(terminal))>quantum,1,'last');
        motorOffRecovery = poweredDecay;
        if ~isempty(lastMotion)
            motorOffRecovery = motorOffTime(lastMotion)+poweredDecay;
        end
        assert(motorOffTime(end)>=motorOffRecovery, 'PositionProbe:UnresolvedRecovery', ...
            'The motor-off probe does not retain a complete stationary window after the measured motion decay.');
        recovery = struct('PoweredDecaySeconds',poweredDecay, ...
            'MotorOffRecoverySeconds',motorOffRecovery, ...
            'MotorOffExcursionRadians',motorOff(end)-motorOff(1), ...
            'TerminalSpanRadians',range(terminal),'EncoderQuantumRadians',quantum);
        fprintf('Position recovery: powered transient %.4g s; recorded motor-off recovery %.4g s.\n', ...
            poweredDecay,motorOffRecovery);
        result = struct('ModelName',"Integrating motor position (P1DI)",'Model',model, ...
            'EstimationWindow',"Stationary baseline and forward pulse before reversal", ...
            'ConfidenceInterpretation',"Local native parameter intervals; zero-delay fits condition on fixed zero delay. Full reversing record supplies the simulation-fit gate.", ...
            'FrequencyUpperConfidenceHz',1/(2*pi*lower(2)), ...
            'VelocityGain',model.Kp,'Tau',model.Tp1,'InputDelay',model.Td, ...
            'InputDelayLowerConfidence',max(0,lower(3)), ...
            'InputDelayUpperConfidence',min(dataset.ExcitationDurationSeconds,upper(3)), ...
            'TransientDecaySeconds',max(poweredDecay,motorOffRecovery),'RecoveryAssessment',recovery, ...
            'FrequencyReferenceHz',1/(2*pi*model.Tp1), ...
            'TimeSeconds',t,'Output',y,'FittedOutput',prediction.OutputData+y(1), ...
            'Residual',data.OutputData-prediction.OutputData, ...
            'FitQuality',metrics,'ConfidenceLevel',StepResponseAnalysis.ConfidenceLevel);
        end
    end
end
