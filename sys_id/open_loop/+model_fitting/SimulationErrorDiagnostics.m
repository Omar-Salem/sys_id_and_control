classdef SimulationErrorDiagnostics
    % Descriptive diagnostics only; neither retunes models nor changes ranking.
    methods
        function result = run(obj, candidates, data, settings)
        validateattributes(settings.StartupFraction, {'numeric'}, ...
            {'scalar', 'real', 'finite', '>', 0, '<', 1});
        validateattributes(settings.MaximumLagSamples, {'numeric'}, ...
            {'scalar', 'integer', 'positive', 'finite'});
        validateattributes(settings.MaximumExcitationHz, {'numeric'}, ...
            {'scalar', 'positive', 'finite'});
        indices = obj.comparison_indices(candidates);
        records = struct([]);
        summaryRows = struct([]);
        failures = struct('Candidate', {}, 'Experiment', {}, ...
            'InitialCondition', {}, 'FailureReason', {});
        experimentCount = numel(obj.experiment_cells(data.OutputData));
        for index = indices(:).'
            candidate = candidates(index);
            for experiment = 1:experimentCount
                runData = getexp(data, experiment);
                for initialCondition = ["z", "e"]
                    try
                        options = compareOptions('InitialCondition', initialCondition);
                        [simulation, fit] = compare(runData, candidate.model, Inf, options);
                        measured = runData.OutputData;
                        simulated = simulation.OutputData;
                        if ~isequal(size(measured), size(simulated)) || ...
                                any(~isfinite(simulated), 'all') || ...
                                any(~isfinite(measured), 'all')
                            error('SYSID:InvalidSimulationError', ...
                                'Measured and simulated records must have matching finite samples.');
                        end
                        record = struct('Candidate', string(candidate.name), ...
                            'Experiment', experiment, 'InitialCondition', initialCondition, ...
                            'SampleTimeSeconds', runData.Ts, 'Input', runData.InputData, ...
                            'Measured', measured, 'Simulated', simulated, ...
                            'Error', measured - simulated, 'FitPercent', fit(:));
                        records = [records; record]; %#ok<AGROW>
                        rows = obj.summarize_record(record, settings);
                        summaryRows = [summaryRows; rows]; %#ok<AGROW>
                    catch exception
                        failures(end + 1) = struct('Candidate', string(candidate.name), ...
                            'Experiment', experiment, 'InitialCondition', initialCondition, ...
                            'FailureReason', string(exception.message)); %#ok<AGROW>
                    end
                end
            end
        end
        result = struct('Summary', struct2table(summaryRows), ...
            'Records', records, 'Failures', struct2table(failures), ...
            'Repeatability', obj.repeatability_report(records, settings, experimentCount), ...
            'Settings', settings, ...
            'Interpretation', "Simulation error y-yhat at infinite prediction horizon. " + ...
                "Estimated initial states use validation outputs and are sensitivity diagnostics only. " + ...
                "Startup split is exploratory, not a settling-time estimate. Spectra and correlations " + ...
                "are descriptive, without significance tests or causal attribution.");
        end

        function print_summary(~, result)
        fprintf('\nSimulation-error investigation (family finalists and best fits at orders 1-3):\n');
        fprintf('  %s\n', result.Interpretation);
        fprintf('  Startup window: first %.2f%% of each record. Later windows retain the original simulation trajectory.\n', ...
            100 * result.Settings.StartupFraction);
        if ~isempty(result.Summary)
            columns = {'Candidate', 'Experiment', 'OutputChannel', 'InitialCondition', ...
                'Window', 'SampleCount', 'FullRecordFitPercent', 'NormalizedRmse', ...
                'Bias', 'MaximumAutocorrelation', 'AutocorrelationLagSamples', ...
                'MaximumInputCorrelation', 'InputCorrelationLagSamples', ...
                'DominantErrorFrequencyHz', 'InBandAcPowerFraction', ...
                'CorrelationAvailable', 'CorrelationFailure', 'SpectrumAvailable', 'SpectrumNote'};
            disp(result.Summary(:, columns));
        end
        fprintf('Repeatability of later zero-state simulation errors (identical aligned input runs only):\n');
        disp(result.Repeatability);
        if ~isempty(result.Failures)
            fprintf('Unavailable simulation diagnostics:\n');
            disp(result.Failures);
        end
        fprintf('Raw mean-error energy fraction includes finite-repeat noise; it is not a systematic-error probability.\n');
        end

        function plot_selected(obj, result, candidateName)
        records = result.Records;
        if isempty(records)
            return
        end
        records = records([records.Candidate] == candidateName);
        if isempty(records)
            return
        end
        figure('Name', 'Selected Plant Simulation Errors', 'NumberTitle', 'off');
        layout = tiledlayout(2, 1);
        for mode = ["z", "e"]
            nexttile;
            hold on;
            indices = find([records.InitialCondition] == mode);
            for index = indices(:).' 
                record = records(index);
                time = (0:size(record.Error, 1)-1).' * record.SampleTimeSeconds;
                plot(time, record.Error, 'DisplayName', sprintf('Run %d', record.Experiment));
            end
            grid on;
            xlabel('Time since record start (s)');
            ylabel('Measured - simulated output');
            title("InitialCondition=" + mode + " (all acquired runs)");
        end
        title(layout, string(candidateName) + " simulation-error sensitivity");
        obj.plot_error_structure(result.Summary, candidateName);
        end
    end

    methods (Access = private)
        function plot_error_structure(~, summary, candidateName)
        rows = summary(summary.Candidate == candidateName & ...
            summary.InitialCondition == "z", :);
        if isempty(rows)
            return
        end
        figure('Name', 'Selected Plant Simulation Error Structure', 'NumberTitle', 'off');
        layout = tiledlayout(3, 2);
        windows = ["Full", "Later"];
        for column = 1:2
            selected = rows(rows.Window == windows(column), :);
            acfAxes = nexttile(layout, column);
            hold(acfAxes, 'on');
            crossAxes = nexttile(layout, column + 2);
            hold(crossAxes, 'on');
            spectrumAxes = nexttile(layout, column + 4);
            hold(spectrumAxes, 'on');
            for index = 1:height(selected)
                row = selected(index, :);
                plot(acfAxes, row.AutocorrelationLags{1}, row.AutocorrelationValues{1});
                plot(crossAxes, row.InputCorrelationLags{1}, row.InputCorrelationValues{1});
                plot(spectrumAxes, row.SpectrumFrequencyHz{1}, row.SpectrumPower{1});
            end
            title(acfAxes, windows(column) + " zero-state errors");
            ylabel(acfAxes, 'Error ACF');
            xlabel(acfAxes, 'Lag (samples; zero excluded)');
            ylabel(crossAxes, 'Error-input correlation');
            xlabel(crossAxes, 'Lag (negative = past input)');
            ylabel(spectrumAxes, 'One-sided AC energy per bin');
            xlabel(spectrumAxes, 'Frequency (Hz; DC excluded)');
            grid(acfAxes, 'on');
            grid(crossAxes, 'on');
            grid(spectrumAxes, 'on');
        end
        title(layout, string(candidateName) + " descriptive error structure (all runs/channels)");
        end

        function indices = comparison_indices(~, candidates)
        indices = find([candidates.familyFinalist]);
        for stateOrder = 1:3
            eligible = find([candidates.screenStatus] == "PASS" & ...
                [candidates.StateOrder] == stateOrder);
            if ~isempty(eligible)
                [~, position] = min([candidates(eligible).ValidationMeanNrmse]);
                indices(end + 1) = eligible(position); %#ok<AGROW>
            end
        end
        indices = unique(indices, 'stable');
        end

        function rows = summarize_record(obj, record, settings)
        count = size(record.Error, 1);
        startupCount = max(1, min(count - 1, ceil(settings.StartupFraction * count)));
        windows = {1:count, 1:startupCount, startupCount+1:count};
        names = ["Full", "Startup", "Later"];
        rows = struct([]);
        if count < 2
            error('SYSID:ShortSimulationRecord', 'Simulation diagnostics require at least two samples.');
        end
        for output = 1:size(record.Error, 2)
            measuredOutput = record.Measured(:, output);
            outputScale = sqrt(mean((measuredOutput - mean(measuredOutput)).^2));
            for windowIndex = 1:numel(windows)
                samples = windows{windowIndex};
                errorSignal = record.Error(samples, output);
                input = record.Input(samples, :);
                row = obj.window_metrics(errorSignal, input, ...
                    record.SampleTimeSeconds, settings);
                row.Candidate = record.Candidate;
                row.Experiment = record.Experiment;
                row.OutputChannel = output;
                row.InitialCondition = record.InitialCondition;
                row.Window = names(windowIndex);
                row.StartSeconds = (samples(1)-1) * record.SampleTimeSeconds;
                row.EndSeconds = (samples(end)-1) * record.SampleTimeSeconds;
                row.InitialMeasuredOutput = record.Measured(1, output);
                row.FullRecordFitPercent = record.FitPercent(output);
                row.NormalizedRmse = nan;
                if isfinite(outputScale) && outputScale > 0
                    row.NormalizedRmse = row.Rmse / outputScale;
                end
                rows = [rows; row]; %#ok<AGROW>
            end
        end
        end

        function metrics = window_metrics(obj, errorSignal, input, sampleTime, settings)
        metrics = struct('SampleCount', numel(errorSignal), ...
            'Rmse', sqrt(mean(errorSignal.^2)), 'Bias', mean(errorSignal), ...
            'CorrelationAvailable', false, 'CorrelationFailure', "", ...
            'MaximumAutocorrelation', nan, 'AutocorrelationLagSamples', nan, ...
            'MaximumInputCorrelation', nan, 'InputCorrelationLagSamples', nan, ...
            'InputChannel', nan, 'AutocorrelationValues', {{zeros(0, 1)}}, ...
            'AutocorrelationLags', {{zeros(0, 1)}}, ...
            'InputCorrelationValues', {{zeros(0, 0)}}, ...
            'InputCorrelationLags', {{zeros(0, 1)}}, ...
            'SpectrumAvailable', false, 'SpectrumNote', "", ...
            'SpectrumFrequencyHz', {{zeros(0, 1)}}, 'SpectrumPower', {{zeros(0, 1)}}, ...
            'DominantErrorFrequencyHz', nan, 'InBandAcPowerFraction', nan);
        try
            if isempty(input) || any(~isfinite(input), 'all')
                error('SYSID:InvalidDiagnosticInput', 'Finite aligned input samples are required.');
            end
            [acf, ~] = model_fitting.ModelFitMetrics.normalized_autocorrelation( ...
                errorSignal, settings.MaximumLagSamples);
            metrics.AutocorrelationValues = {acf};
            metrics.AutocorrelationLags = {(1:numel(acf)).'};
            [metrics.MaximumAutocorrelation, position] = max(abs(acf));
            metrics.AutocorrelationLagSamples = position;
            cross = zeros(2 * numel(acf) + 1, size(input, 2));
            for channel = 1:size(input, 2)
                cross(:, channel) = model_fitting.ModelFitMetrics.normalized_cross_correlation( ...
                    errorSignal, input(:, channel), settings.MaximumLagSamples);
            end
            [metrics.MaximumInputCorrelation, position] = max(abs(cross(:)));
            [lagIndex, metrics.InputChannel] = ind2sub(size(cross), position);
            metrics.InputCorrelationLagSamples = lagIndex - numel(acf) - 1;
            metrics.InputCorrelationValues = {cross};
            metrics.InputCorrelationLags = {(-numel(acf):numel(acf)).'};
            metrics.CorrelationAvailable = true;
        catch exception
            metrics.CorrelationFailure = string(exception.message);
        end
        spectrum = obj.error_spectrum(errorSignal, sampleTime, settings.MaximumExcitationHz);
        fields = string(fieldnames(spectrum));
        for field = fields.'
            metrics.(field) = spectrum.(field);
        end
        end

        function spectrum = error_spectrum(~, signal, sampleTime, ceilingHz)
        spectrum = struct('SpectrumAvailable', false, 'SpectrumNote', "", ...
            'SpectrumFrequencyHz', {{zeros(0, 1)}}, 'SpectrumPower', {{zeros(0, 1)}}, ...
            'DominantErrorFrequencyHz', nan, 'InBandAcPowerFraction', nan);
        if numel(signal) < 4 || any(~isfinite(signal)) || sampleTime <= 0
            spectrum.SpectrumNote = "Insufficient finite samples or invalid sample time.";
            return
        end
        count = numel(signal);
        transform = fft(signal - mean(signal));
        power = abs(transform(1:floor(count/2)+1)).^2 / count^2;
        if rem(count, 2) == 0
            power(2:end-1) = 2 * power(2:end-1);
        else
            power(2:end) = 2 * power(2:end);
        end
        power(1) = 0; % DC bias is reported separately.
        frequencies = (0:floor(count/2)).' / (count * sampleTime);
        spectrum.SpectrumFrequencyHz = {frequencies};
        spectrum.SpectrumPower = {power};
        if sum(power) <= 0
            spectrum.SpectrumNote = "No AC error energy; dominant frequency is undefined.";
            return
        end
        spectrum.SpectrumAvailable = true;
        spectrum.SpectrumNote = "Rectangular-window one-sided energy spectrum; leakage possible; DC excluded.";
        [~, peak] = max(power);
        spectrum.DominantErrorFrequencyHz = frequencies(peak);
        inBand = frequencies > 0 & frequencies <= min(ceilingHz, 1/(2*sampleTime));
        if any(inBand)
            spectrum.InBandAcPowerFraction = sum(power(inBand)) / sum(power);
        else
            spectrum.SpectrumNote = "Window too short to resolve nonzero frequencies below the excitation ceiling.";
        end
        end

        function report = repeatability_report(~, records, settings, expectedRunCount)
        rows = struct([]);
        if isempty(records)
            report = table();
            return
        end
        for candidate = unique([records.Candidate], 'stable')
            runs = records([records.Candidate] == candidate & [records.InitialCondition] == "z");
            row = struct('Candidate', candidate, 'Available', false, ...
                'FailureReason', "At least two aligned complete runs are required.", ...
                'RunCount', numel(runs), 'MeanErrorRms', nan, ...
                'BetweenRunStdRms', nan, 'RawMeanErrorEnergyFraction', nan);
            if numel(runs) >= 2 && numel(runs) == expectedRunCount
                aligned = true;
                reference = runs(1);
                for index = 2:numel(runs)
                    aligned = aligned && isequal(runs(index).Input, reference.Input) && ...
                        isequal(size(runs(index).Error), size(reference.Error)) && ...
                        runs(index).SampleTimeSeconds == reference.SampleTimeSeconds;
                end
                if aligned
                    errors = cat(3, runs.Error);
                    start = ceil(settings.StartupFraction * size(errors, 1)) + 1;
                    errors = errors(start:end, :, :);
                    meanError = mean(errors, 3);
                    row.MeanErrorRms = sqrt(mean(meanError.^2, 'all'));
                    row.BetweenRunStdRms = sqrt(mean(var(errors, 0, 3), 'all'));
                    totalEnergy = mean(errors.^2, 'all');
                    if totalEnergy > 0
                        row.RawMeanErrorEnergyFraction = mean(meanError.^2, 'all') / totalEnergy;
                    end
                    row.Available = true;
                    row.FailureReason = "";
                else
                    row.FailureReason = "Inputs, record lengths, channel counts, or sample times are not aligned.";
                end
            end
            rows = [rows; row]; %#ok<AGROW>
        end
        report = struct2table(rows);
        end

        function runs = experiment_cells(~, samples)
        if iscell(samples)
            runs = samples;
        else
            runs = {samples};
        end
        end
    end
end
