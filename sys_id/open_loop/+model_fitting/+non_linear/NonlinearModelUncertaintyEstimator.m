classdef NonlinearModelUncertaintyEstimator
    % Empirical spectral discrepancies on acquired inputs, not a global nonlinear FRF.
    methods
        function result = run(obj, modelFit, identification, settings, options)
            arguments
                obj %#ok<INUSA>
                modelFit struct
                identification struct
                settings struct = struct('minimumInputPowerFraction', .001, ...
                    'minimumNominalOutputPowerFraction', .001, 'maximumFrequencyPoints', 512)
                options.Simulate (1, 1) function_handle = @simulate_output
            end
            validate_settings(settings);
            candidates = modelFit.FamilyFinalists;
            [~, indices] = unique(string({candidates.Family}), 'stable');
            candidates = candidates(indices);
            if numel(candidates) < 2
                error('ModelUncertainty:InsufficientModelFamilies', ...
                    'At least two fitted nonlinear model families are required to report family spread.');
            end
            [frequency, sampleTime] = supported_frequency_grid(identification.Training, settings);
            validation = identification.Validation;
            experimentCount = number_of_experiments(validation);
            errors = nan(numel(frequency), experimentCount, numel(candidates));
            residualErrors = nan(numel(frequency), experimentCount);
            support = false(numel(frequency), experimentCount);
            inputRanges = nan(experimentCount, 2);
            angleRanges = nan(experimentCount, 2);
            residualRms = nan(experimentCount, 1);
            residualBias = nan(experimentCount, 1);
            for experiment = 1:experimentCount
                data = getexp(validation, experiment);
                [u, y] = validate_experiment(data, sampleTime);
                nominal = validate_simulation(options.Simulate(data, modelFit.BestModel), numel(y));
                inputSpectrum = project_signal(u, frequency, sampleTime);
                nominalSpectrum = project_signal(nominal, frequency, sampleTime);
                inputPower = abs(inputSpectrum).^2;
                nominalPower = abs(nominalSpectrum).^2;
                mask = inputPower >= settings.minimumInputPowerFraction * max(inputPower) & ...
                    nominalPower >= settings.minimumNominalOutputPowerFraction * max(nominalPower) & ...
                    inputPower > 0 & nominalPower > 0;
                if nnz(mask) < 2
                    error('ModelUncertainty:InsufficientFrequencySupport', ...
                        'Validation experiment %d has fewer than two excited, resolved nominal-output bins.', experiment);
                end
                support(:, experiment) = mask;
                residualSpectrum = project_signal(y - nominal, frequency, sampleTime);
                residualErrors(mask, experiment) = abs(residualSpectrum(mask)) ./ abs(nominalSpectrum(mask));
                residualRms(experiment) = sqrt(mean((y - nominal).^2));
                residualBias(experiment) = mean(y - nominal);
                inputRanges(experiment, :) = [min(u), max(u)];
                angleRanges(experiment, :) = [min(y), max(y)];
                for candidate = 1:numel(candidates)
                    output = validate_simulation(options.Simulate(data, candidates(candidate).Model), numel(y));
                    spectrum = project_signal(output, frequency, sampleTime);
                    errors(mask, experiment, candidate) = ...
                        abs(spectrum(mask) - nominalSpectrum(mask)) ./ abs(nominalSpectrum(mask));
                end
            end
            familyEnvelope = max(max(errors, [], 3, 'omitnan'), [], 2, 'omitnan');
            residualEnvelope = max(residualErrors, [], 2, 'omitnan');
            envelope = max(familyEnvelope, residualEnvelope);
            [worstError, position] = max(envelope, [], 'omitnan');
            supportedFrequency = frequency(any(support, 2));
            result = struct( ...
                'Interpretation', "Empirical validation-trajectory spectral discrepancies and model-structure/scenario spread; " + ...
                    "not a global transfer function, confidence interval, or robust uncertainty bound. " + ...
                    "Unsupported bins are NaN. No guarantee outside measured amplitudes or frequency bins.", ...
                'DataSource', "Validation; test data is not used", ...
                'FrequencyRadPerSecond', frequency, 'NyquistRadPerSecond', pi / sampleTime, ...
                'SupportedFrequencyMinimumRadPerSecond', supportedFrequency(1), ...
                'SupportedFrequencyMaximumRadPerSecond', supportedFrequency(end), ...
                'CandidateNames', string({candidates.Name}).', ...
                'CandidateFamilies', string({candidates.Family}).', ...
                'CandidateRelativeErrors', errors, 'SupportedBinsByExperiment', support, ...
                'SupportedExperimentCount', sum(support, 2), ...
                'FamilyRelativeErrorEnvelope', familyEnvelope, ...
                'ValidationRelativeErrors', residualErrors, ...
                'ValidationRelativeErrorEnvelope', residualEnvelope, ...
                'RelativeErrorEnvelope', envelope, 'WorstCaseRelativeError', worstError, ...
                'WorstCaseFrequencyRadPerSecond', frequency(position), ...
                'ValidationInputRanges', inputRanges, 'ValidationAngleRangesRadians', angleRanges, ...
                'ValidationResidualRmsRadians', residualRms, ...
                'ValidationResidualBiasRadians', residualBias, 'Settings', settings);
            fprintf('\nNonlinear empirical uncertainty over %.4g to %.4g rad/s:\n', ...
                supportedFrequency(1), supportedFrequency(end));
            fprintf('  %s\n', result.Interpretation);
            [familyPeak, familyPosition] = max(familyEnvelope, [], 'omitnan');
            [residualPeak, residualPosition] = max(residualEnvelope, [], 'omitnan');
            fprintf('  Worst model-family spread: %.2f%% at %.4g rad/s.\n', ...
                100 * familyPeak, frequency(familyPosition));
            fprintf('  Worst validation measurement discrepancy: %.2f%% at %.4g rad/s.\n', ...
                100 * residualPeak, frequency(residualPosition));
            fprintf('  Worst combined empirical discrepancy: %.2f%% at %.4g rad/s.\n', ...
                100 * worstError, frequency(position));
        end
    end
end

function [frequency, sampleTime] = supported_frequency_grid(training, settings)
count = number_of_experiments(training);
lengths = zeros(count, 1);
first = getexp(training, 1);
sampleTime = first.Ts;
for experiment = 1:count
    [u, ~] = validate_experiment(getexp(training, experiment), sampleTime);
    lengths(experiment) = numel(u);
end
sampleCount = min(lengths);
bins = (1:floor(sampleCount / 2)).';
frequency = 2 * pi * bins / (sampleCount * sampleTime);
supported = false(size(frequency));
for experiment = 1:count
    [u, ~] = validate_experiment(getexp(training, experiment), sampleTime);
    power = abs(project_signal(u, frequency, sampleTime)).^2;
    supported = supported | (power > 0 & power >= settings.minimumInputPowerFraction * max(power));
end
frequency = frequency(supported);
if numel(frequency) > settings.maximumFrequencyPoints
    indices = unique(round(linspace(1, numel(frequency), settings.maximumFrequencyPoints)));
    frequency = frequency(indices);
end
if numel(frequency) < 2
    error('ModelUncertainty:InsufficientFrequencyRange', ...
        'Training inputs must excite at least two frequency bins.');
end
end

function spectrum = project_signal(signal, frequency, sampleTime)
% Separate Hann-windowed records; never concatenate independent experiments.
signal = signal(:);
window = hann(numel(signal), 'symmetric');
values = (signal - mean(signal)) .* window;
spectrum = freqz(values, 1, frequency * sampleTime) / sum(window);
end

function count = number_of_experiments(data)
outputs = data.OutputData;
count = 1;
if iscell(outputs)
    count = numel(outputs);
end
end

function [u, y] = validate_experiment(data, sampleTime)
u = double(data.InputData);
y = double(data.OutputData);
validateattributes(sampleTime, {'numeric'}, {'scalar', 'finite', 'positive'});
if ~isequal(data.Ts, sampleTime) || size(u, 2) ~= 1 || size(y, 2) ~= 1 || ...
        numel(u) ~= numel(y) || numel(u) < 8 || ...
        any(~isfinite(u)) || any(~isfinite(y))
    error('ModelUncertainty:InvalidExperiment', ...
        'Uncertainty estimation needs finite SISO records with a common sample time and at least eight samples.');
end
end

function output = simulate_output(data, model)
response = compare(data, model, Inf, compareOptions('InitialCondition', 'z'));
output = response.OutputData;
end

function output = validate_simulation(output, count)
if ~isnumeric(output) || ~isvector(output) || numel(output) ~= count || any(~isfinite(output))
    error('ModelUncertainty:InvalidModelResponse', ...
        'Every nonlinear family must produce a finite simulation at every validation sample.');
end
output = double(output(:));
end

function validate_settings(settings)
validateattributes(settings.minimumInputPowerFraction, {'numeric'}, {'scalar', 'finite', '>', 0, '<', 1});
validateattributes(settings.minimumNominalOutputPowerFraction, {'numeric'}, {'scalar', 'finite', '>', 0, '<', 1});
validateattributes(settings.maximumFrequencyPoints, {'numeric'}, {'scalar', 'finite', 'integer', '>=', 2});
end
