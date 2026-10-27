% Bounded, training/validation-only diagnosis of the latest captured datasets.
scriptRoot = fileparts(mfilename('fullpath'));
plantRoot = fileparts(fileparts(scriptRoot));
datasetPath = fullfile(plantRoot,'data','aeropendulum_open_loop.mat');
diagnosticRoot = fullfile(plantRoot,'data',"model_diagnosis_"+ ...
    string(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
mkdir(diagnosticRoot);
copyfile(datasetPath,fullfile(diagnosticRoot,'datasets.mat'));
copyfile(mfilename('fullpath')+".m",fullfile(diagnosticRoot,'diagnosis_source.m'));
snapshot = load(fullfile(diagnosticRoot,'datasets.mat'), ...
    'cfg','identification','systemDynamics','deadzone');
training = snapshot.identification.Training;
validation = snapshot.identification.Validation;
stepModel = snapshot.systemDynamics.Model;
stepModel.InputName = training.InputName;
stepModel.OutputName = training.OutputName;
comparisonOptions = compareOptions('InitialCondition','z');
baseline = model_fitting.ModelFitMetrics.evaluate_dataset(validation,stepModel,comparisonOptions);
fprintf('Unchanged SOPDT: worst validation %.2f%%; mean %.2f%%.\n',baseline.MinimumFitPercent,baseline.MeanFitPercent);

% A breakaway bracket is a movement threshold, not a calibrated thrust law.
% Test its implications without fitting a threshold to validation data.
deadbandOffsets = [snapshot.deadzone.LowerBoundUs snapshot.deadzone.BreakawayCommandUs]- ...
    snapshot.identification.Coordinates.InputOffsetUs;
stepAmplitude = snapshot.systemDynamics.StepCommand-snapshot.systemDynamics.BaselineCommand;
thresholdDiagnostics = struct('ThresholdAboveOffUs',{},'Validation',{});
for threshold = deadbandOffsets
    transformed = validation;
    transformed.InputData = cellfun(@(u) max(0,u-threshold)* ...
        stepAmplitude/(stepAmplitude-threshold),validation.InputData,'UniformOutput',false);
    metrics = model_fitting.ModelFitMetrics.evaluate_dataset(transformed,stepModel,comparisonOptions);
    thresholdDiagnostics(end+1) = struct('ThresholdAboveOffUs',threshold,'Validation',metrics); %#ok<SAGROW>
    fprintf('Fixed SOPDT + threshold %.0f us above off: worst validation %.2f%%.\n',threshold,metrics.MinimumFitPercent);
end

% Anti-aliased fitting copies retain >=10 samples/cycle at the protected ceiling.
original = getexp(training,1);
ceilingHz = 3*max(snapshot.systemDynamics.BandwidthHz,snapshot.systemDynamics.BandwidthUpperConfidenceHz);
factor = max(1,floor(1/original.Ts/(10*ceilingHz)));
training = resample(training,1,factor);
validation = resample(validation,1,factor);
sample = getexp(training,1);
trainingDelay = delayest(detrend(training,0));
stepDelay = round(snapshot.systemDynamics.InputDelay/sample.Ts);
delays = unique([trainingDelay stepDelay]);
fprintf('Fitting sample rate %.2f Hz; diagnostic delays %s samples (training estimate and step estimate).\n', ...
    1/sample.Ts,mat2str(delays));
fprintf('These hypotheses do not certify a physical transport delay. Test data stays held out.\n');
normalization = struct('MotorOffCommandUs',0,'CommandSpanUs',diff(snapshot.identification.CommandLimits));
arxOptions = nlarxOptions('Display','off','Focus','simulation');
arxOptions.SearchOptions.MaxIterations = 15;
hwOptions = nlhwOptions('Display','off');
hwOptions.SearchOptions.MaxIterations = 15;
specifications = struct('Name',{},'Family',{},'Fit',{});
for order = [2 4]
    for delay = delays
        specifications(end+1) = struct('Name',"Local NLARX order "+order+" delay "+delay, ...
            'Family',"local-nlarx",'Fit',@(d) AeropendulumPhysicsNlarx.fit(d,order,delay,normalization,arxOptions)); %#ok<SAGROW>
        specifications(end+1) = struct('Name',"Quadratic Hammerstein order "+order+" delay "+delay, ...
            'Family',"quadratic-hw",'Fit',@(d) nlhw(d,[order order delay],idPolynomial1D(2),idUnitGain,hwOptions)); %#ok<SAGROW>
        specifications(end+1) = struct('Name',"Piecewise Hammerstein order "+order+" delay "+delay, ...
            'Family',"piecewise-hw",'Fit',@(d) nlhw(d,[order order delay],idPiecewiseLinear(6),idUnitGain,hwOptions)); %#ok<SAGROW>
    end
end
settings = struct('MinimumValidationFitPercent',0,'ResidualMaximumLagSamples',25);
save(fullfile(diagnosticRoot,'setup.mat'),'baseline','thresholdDiagnostics','factor', ...
    'delays','trainingDelay','stepDelay','ceilingHz','settings','datasetPath');
pool = gcp('nocreate');
if isempty(pool), parpool('Processes',4); end
[outcomes,executionMode] = model_fitting.NonlinearCandidateExecutor.run( ...
    specifications,training,validation,settings,true, ...
    Completed=@(index,outcome) save_outcome(diagnosticRoot,index,outcome));
rows = cellfun(@(o) o.Row,outcomes,'UniformOutput',false);
rows = rows(~cellfun(@isempty,rows));
rows = [rows{:}];
metrics = [rows.Validation];
ranking = table(string({rows.Name}).',[metrics.MinimumFitPercent].',[metrics.MeanFitPercent].', ...
    'VariableNames',{'Candidate','WorstValidationFitPercent','MeanValidationFitPercent'});
ranking = sortrows(ranking,'MeanValidationFitPercent','descend');
disp(ranking);
save(fullfile(diagnosticRoot,'results.mat'),'outcomes','ranking','executionMode');
writetable(ranking,fullfile(diagnosticRoot,'ranking.csv'));
fprintf('Saved diagnosis and original capture snapshot: %s\n',diagnosticRoot);

function save_outcome(root,index,outcome)
save(fullfile(root,sprintf('candidate_%02d.mat',index)),'outcome');
end
