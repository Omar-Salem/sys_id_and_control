classdef AeropendulumDataRichnessAnalysis
    methods
        function result = run(~, identification, passiveDynamics)
            limits = struct('maximumConditionNumber', 1e7, ...
                'minimumHighFrequencyPowerPercent', 5, ...
                'minimumResponseToNoiseRatio', 9, 'minimumCommandLevels', 3);
            validateattributes(passiveDynamics.naturalFrequencyRadPerSecond, {'numeric'}, ...
                {'scalar', 'finite', 'positive'});
            rowCount = 2;
            frequencyHz = passiveDynamics.naturalFrequencyRadPerSecond / (2 * pi);
            checks = check_datasets(identification, rowCount, frequencyHz, limits);
            result = struct();
            if all(checks.Passed)
                % The local linear order guides nonlinear candidate complexity.
                orderAnalysis = DataRichnessAnalysis();
                result = orderAnalysis.discover_order(identification.Training);
                rowCount = 2 * result.EstimatedOrder;
                checks = check_datasets(identification, rowCount, frequencyHz, limits);
            end
            result.Passed = all(checks.Passed);
            result.CheckTable = checks;
            result.HankelRows = rowCount;
            result.ReferenceFrequencyHz = frequencyHz;
            result.Settings = limits;
            disp(checks);
        end
    end
end

function checks = check_datasets(identification, rowCount, frequencyHz, limits)
names = ["Training", "Validation", "Test"];
rows = cell(numel(names), 1);
for index = 1:numel(names)
    rows{index} = check_dataset(identification.(names(index)), ...
        names(index), rowCount, frequencyHz, limits);
end
checks = struct2table(vertcat(rows{:}));
end

function check = check_dataset(data, name, rowCount, frequencyHz, limits)
inputs = as_experiments(data.InputData);
outputs = as_experiments(data.OutputData);
sampleTimes = data.Ts;
if iscell(sampleTimes)
    sampleTimes = cell2mat(sampleTimes);
end
validateattributes(sampleTimes, {'numeric'}, {'vector', 'finite', 'positive'});
if isscalar(sampleTimes)
    sampleTimes = repmat(sampleTimes, numel(inputs), 1);
end
valid = numel(inputs) == numel(outputs) && numel(sampleTimes) == numel(inputs) && ~isempty(inputs);
conditionNumber = Inf;
highPower = 0;
totalPower = 0;
minimumSnr = Inf;
levels = zeros(numel(inputs), 1);
blocks = cell(size(inputs));
for index = 1:numel(inputs)
    u = double(inputs{index});
    y = double(outputs{index});
    if ~isvector(u) || ~isvector(y) || numel(u) ~= numel(y) || ...
            numel(u) < 2 * rowCount || any(~isfinite(u(:))) || any(~isfinite(y(:)))
        valid = false;
        continue
    end
    u = u(:);
    y = y(:);
    levels(index) = max(u) - min(u);
    centered = u - mean(u);
    scale = norm(centered);
    if scale <= eps
        valid = false;
        continue
    end
    blocks{index} = DataRichnessAnalysis.input_hankel_matrix({centered / scale}, rowCount);
    power = abs(fft(centered)).^2;
    positive = 2:(floor(numel(u) / 2) + 1);
    frequencies = (positive - 1).' / (numel(u) * sampleTimes(index));
    highPower = highPower + sum(power(positive(frequencies >= frequencyHz)));
    totalPower = totalPower + sum(power(positive));
    firstChange = find(u ~= u(1), 1);
    if isempty(firstChange) || firstChange < 4
        valid = false;
        continue
    end
    baseline = y(1:firstChange-1);
    noise = 1.4826 * median(abs(baseline - median(baseline)));
    response = diff(prctile(y, [5 95]));
    minimumSnr = min(minimumSnr, response / max(noise, eps(max(1, max(abs(y))))));
end
if valid
    singularValues = svd(horzcat(blocks{:}), 'econ');
    if numel(singularValues) >= rowCount && singularValues(end) > 0
        conditionNumber = (singularValues(1) / singularValues(end))^2;
    end
end
levelCount = numel(unique(levels(levels > 0)));
highFrequencyPercent = 100 * highPower / max(totalPower, realmin);
check = struct('Dataset', name, 'Experiments', numel(inputs), ...
    'ValidData', valid, 'CommandLevels', levelCount, ...
    'InformationConditionNumber', conditionNumber, ...
    'HighFrequencyPowerPercent', highFrequencyPercent, 'MinimumResponseSnr', minimumSnr, ...
    'MatrixPassed', conditionNumber <= limits.maximumConditionNumber, ...
    'FrequencyPassed', highFrequencyPercent >= limits.minimumHighFrequencyPowerPercent, ...
    'LevelsPassed', levelCount >= limits.minimumCommandLevels, ...
    'ResponsePassed', minimumSnr >= limits.minimumResponseToNoiseRatio);
check.Passed = valid && check.MatrixPassed && check.FrequencyPassed && ...
    check.LevelsPassed && check.ResponsePassed;
end

function experiments = as_experiments(values)
if iscell(values)
    experiments = values;
else
    experiments = {values};
end
end
