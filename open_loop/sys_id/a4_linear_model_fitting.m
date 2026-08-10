%% ========================================================================
%  LINEAR MODELS
%  ========================================================================

minimumSearchOrder = 6;
maximumSearchOrder = max(minimumSearchOrder, min(8, double(estimated_order) + 5));
maximumStateSpaceOrder = max(8, maximumSearchOrder);
minimumInputDelaySamples = 1;
maximumInputDelaySamples = 6;
inputDelayCandidates = minimumInputDelaySamples:maximumInputDelaySamples;

candidateRows = make_empty_candidate_rows();

fprintf("Searching transfer-function models");
for poleCount = 1:maximumSearchOrder
    for zeroCount = 0:poleCount
        for inputDelay = inputDelayCandidates
            candidateName = sprintf("tfest np=%d nz=%d nk=%d", ...
                poleCount, zeroCount, inputDelay);
            candidateRows = try_add_candidate( ...
                candidateRows, ...
                candidateName, ...
                @() tfest(training, poleCount, zeroCount, inputDelay, "Ts", training.Ts{1}), ...
                validation, ...
                extrapolation);
        end
    end
    fprintf(".");
end
fprintf("\n");

fprintf("Searching ARX models");
for na = 1:maximumSearchOrder
    for nb = 1:maximumSearchOrder
        for nk = inputDelayCandidates
            candidateName = sprintf("arx na=%d nb=%d nk=%d", na, nb, nk);
            candidateRows = try_add_candidate( ...
                candidateRows, ...
                candidateName, ...
                @() arx(training, [na nb nk]), ...
                validation, ...
                extrapolation);
        end
    end
    fprintf(".");
end
fprintf("\n");

fprintf("Searching state-space models");
ssOptions = ssestOptions("Display", "off", "EnforceStability", true);
for modelOrder = 1:maximumStateSpaceOrder
    candidateName = sprintf("ssest order=%d", modelOrder);
    candidateRows = try_add_candidate( ...
        candidateRows, ...
        candidateName, ...
        @() ssest(training, modelOrder, "Feedthrough", false, ssOptions), ...
        validation, ...
        extrapolation);
    fprintf(".");
end
fprintf("\n");
candidateRows = sort_candidate_rows(candidateRows);
bestCandidate = candidateRows(1);
best_model = bestCandidate.model;

topCandidateCount = min(10, numel(candidateRows));
print_candidate_table("Top model candidates", candidateRows(1:topCandidateCount));
print_best_family_summary(candidateRows);
print_model_summary("Selected model", bestCandidate);

plot_selected_model_diagnostics(best_model, validation);

function candidateRows = make_empty_candidate_rows()
candidateRows = struct( ...
    "name", strings(0, 1), ...
    "model", cell(0, 1), ...
    "validationFit", zeros(0, 1), ...
    "extrapolationFit", zeros(0, 1), ...
    "validationLag", zeros(0, 1), ...
    "extrapolationLag", zeros(0, 1), ...
    "aic", zeros(0, 1), ...
    "bic", zeros(0, 1), ...
    "score", zeros(0, 1));
end

function candidateRows = try_add_candidate(candidateRows, candidateName, modelFactory, validation, extrapolation)
try
    candidateModel = modelFactory();
    [validationFit, validationLag] = evaluate_model(validation, candidateModel);
    [extrapolationFit, extrapolationLag] = evaluate_model(extrapolation, candidateModel);

    candidateRows(end + 1).name = string(candidateName);
    candidateRows(end).model = candidateModel;
    candidateRows(end).validationFit = validationFit;
    candidateRows(end).extrapolationFit = extrapolationFit;
    candidateRows(end).validationLag = validationLag;
    candidateRows(end).extrapolationLag = extrapolationLag;
    candidateRows(end).aic = aic(candidateModel, "AIC");
    candidateRows(end).bic = aic(candidateModel, "BIC");
    candidateRows(end).score = score_candidate( ...
        validationFit, ...
        extrapolationFit, ...
        validationLag, ...
        extrapolationLag);
catch exception
    fprintf("Skipped %s: %s\n", candidateName, exception.message);
end
end

function sortedCandidates = sort_candidate_rows(candidateRows)
if isempty(candidateRows)
    error("SYSID:NoModelCandidates", ...
        "No model candidates were estimated successfully.");
end

[~, sortIndex] = sort([candidateRows.score], "descend");
sortedCandidates = candidateRows(sortIndex);
end

function score = score_candidate(validationFit, extrapolationFit, validationLag, extrapolationLag)
worstFit = min(validationFit, extrapolationFit);
worstLag = max(validationLag, extrapolationLag);
score = worstFit - 10 * worstLag;
end


function print_model_summary(summaryTitle, candidate)
fprintf("\n%s:\n", char(summaryTitle));
print_candidate_table_header();
print_candidate_row(candidate);
end

function print_candidate_table(summaryTitle, candidates)
fprintf("\n%s:\n", char(summaryTitle));
print_candidate_table_header();

for candidateIndex = 1:numel(candidates)
    print_candidate_row(candidates(candidateIndex));
end
end

function print_candidate_table_header()
fprintf('%28s | %15s | %18s | %14s | %17s | %10s | %10s | %10s\n', ...
    'Candidate', 'Validation Fit', 'Extrapolation Fit', ...
    'Validation Lag', 'Extrapolation Lag', 'AIC', 'BIC', 'Score');
fprintf('%s\n', repmat('-', 1, 139));
end

function print_candidate_row(candidate)
fprintf('%28s | %14.2f%% | %17.2f%% | %14.4f | %17.4f | %10.2f | %10.2f | %10.2f\n', ...
    candidate.name, ...
    candidate.validationFit, ...
    candidate.extrapolationFit, ...
    candidate.validationLag, ...
    candidate.extrapolationLag, ...
    candidate.aic, ...
    candidate.bic, ...
    candidate.score);
end

function print_best_family_summary(candidateRows)
familyNames = strings(numel(candidateRows), 1);

for candidateIndex = 1:numel(candidateRows)
    familyNames(candidateIndex) = extract_candidate_family(candidateRows(candidateIndex).name);
end

uniqueFamilyNames = unique(familyNames, "stable");
bestFamilyCandidates = repmat(candidateRows(1), numel(uniqueFamilyNames), 1);

for familyIndex = 1:numel(uniqueFamilyNames)
    matchIndex = find(familyNames == uniqueFamilyNames(familyIndex), 1);
    bestFamilyCandidates(familyIndex) = candidateRows(matchIndex);
end

print_candidate_table("Best candidate per model family", bestFamilyCandidates);
end

function familyName = extract_candidate_family(candidateName)
nameParts = split(string(candidateName));
familyName = nameParts(1);
end

function plot_selected_model_diagnostics(bestModel, validation)
fprintf("Selected model diagnostics: plotting figures...\n");
plantModel = tf(bestModel);

figure(Name="Selected Plant Validation Compare", NumberTitle="off");
compare(validation, bestModel);
grid on;

figure(Name="Selected Plant Residuals", NumberTitle="off");
resid(validation, bestModel);

figure(Name="Selected Plant Bode Plot", NumberTitle="off");
bode(plantModel);
grid on;
title("Selected Plant Bode Plot");

figure(Name="Selected Plant Pole-Zero Map", NumberTitle="off");
pzmap(plantModel);
grid on;
title("Selected Plant Pole-Zero Map");

figure(Name="Selected Plant Nyquist Plot", NumberTitle="off");
nyquist(plantModel);
grid on;
title("Selected Plant Nyquist Plot");
end

function [fit, worstResidualLag] = evaluate_model(data, model)
[~, fitCell] = compare(data, model);
fitValues = cell2mat(fitCell(:));
fit = min(fitValues);
residualData = resid(data, model);
worstResidualLag = worst_residual_lag1(residualData);
end

function worstLag = worst_residual_lag1(residualData)
residuals = residualData.OutputData;
worstLag = 0;

for experimentIndex = 1:numel(residuals)
    residual = double(residuals{experimentIndex}(:));
    lag = local_corr(residual(1:end-1), residual(2:end));
    worstLag = max(worstLag, abs(lag));
end
end

function correlation = local_corr(firstValues, secondValues)
firstValues = firstValues(:) - mean(firstValues);
secondValues = secondValues(:) - mean(secondValues);
denominator = norm(firstValues) * norm(secondValues);
if denominator <= eps
    correlation = 0;
    return
end

correlation = (firstValues.' * secondValues) / denominator;
end
