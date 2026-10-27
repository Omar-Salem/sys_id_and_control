function run_audit_aeropendulum_angle
% Saved-data measurement/ODE audit. No acquisition, estimation or model selection.
scriptRoot = fileparts(mfilename('fullpath'));
plantRoot = fileparts(fileparts(scriptRoot));
snapshot = load(fullfile(plantRoot,'data','aeropendulum_fitting_datasets.mat'));
archive = load(fullfile(plantRoot,'data','aeropendulum_fitting_candidate_archive.mat'));
outputRoot = fullfile(plantRoot,'data','angle_audit');
if ~isfolder(outputRoot), mkdir(outputRoot); end
outcomes = archive.outcomes;
eligible = find(cellfun(@(o) ~isempty(o.Row) && o.Row.Family == "idnlgrey",outcomes));
losses = cellfun(@(o) o.Row.Validation.MeanNrmse,outcomes(eligible));
[~,winner] = min(losses);
candidate = outcomes{eligible(winner)}.Row;
model = candidate.Model;
factor = archive.factor;
settlingSeconds = snapshot.systemDynamics.SettlingTime;
baseline = snapshot.identification.Coordinates.OutputOffsetRadians;
offset = snapshot.identification.Coordinates.InputOffsetUs;
fprintf('Auditing saved ODE: %s; delay %.4f s.\n',candidate.Name,model.InputDelay);
fprintf('Coordinates: pitch minus %.8f rad; command minus %.0f us.\n',baseline,offset);
disp(model.Plant.Parameters);
summary = table;
segments = table;
features = table;
parameterNames = string({model.Plant.Parameters.Name}).';
parameterValues = [model.Plant.Parameters.Value].';
parameters = table(parameterNames,parameterValues);
writetable(parameters,fullfile(outputRoot,'ode_parameters.csv'));
traces = cell(2,1);
captureIndex = 0;
splitNames = ["Training","Validation"];
for splitIndex = 1:numel(splitNames)
    split = splitNames(splitIndex);
    original = snapshot.identification.(split);
    data = resample(original,1,factor);
    traces{splitIndex} = cell(numel(data.ExperimentName),1);
    figureHandle = figure('Visible','off','Position',[0 0 1400 1000]);
    tiledlayout(3,2);
    for runIndex = 1:numel(data.ExperimentName)
        captureIndex = captureIndex+1;
        rawRun = snapshot.identification.RawRuns{captureIndex};
        full = getexp(original,runIndex);
        filtered = unwrap(double(rawRun.y(:,1)))-baseline;
        command = double(rawRun.u)-offset;
        assert(isequal(size(filtered),size(full.OutputData)) && ...
            max(abs(filtered-full.OutputData)) < 1e-10, ...
            'AngleAudit:ChannelMismatch','Saved operational output does not match filtered capture.');
        assert(max(abs(command-full.InputData)) < 1e-10, ...
            'AngleAudit:InputMismatch','Saved input offset does not match captured command.');
        assert(size(rawRun.y,2) >= 2,'AngleAudit:RawUnavailable','No diagnostic angle channel.');
        rawAngle = unwrap(double(rawRun.y(:,2)))-baseline;
        % Diagnostic replay only: never substitute raw angle in model evaluation.
        rawCopy = full;
        rawCopy.OutputData = rawAngle;
        rawCopy = resample(rawCopy,1,factor);
        measured = getexp(data,runIndex);
        predicted = compare(measured,model,Inf,compareOptions('InitialCondition','z'));
        y = measured.OutputData;
        prediction = predicted.OutputData;
        u = measured.InputData;
        t = (0:numel(y)-1)'*measured.Ts;
        error = y-prediction;
        speed = gradient(smoothdata(y,'movmean',max(3,round(.1/measured.Ts))),measured.Ts);
        changed = [true;abs(diff(u))>.5];
        lastChange = cummax(t.*changed);
        startup = t < settlingSeconds;
        masks = {true(size(t)),startup,~startup & abs(speed)>.02, ...
            ~startup & abs(speed)<=.02,~startup & t-lastChange>=settlingSeconds};
        labels = ["Whole run","Startup","Later moving","Later quiet","Command settled"];
        for phase = 1:numel(masks)
            mask = masks{phase};
            rmsError = NaN; bias = NaN;
            if any(mask)
                rmsError = rms(error(mask)); bias = mean(error(mask));
            end
            segments = [segments;table(split,runIndex,labels(phase),nnz(mask)*measured.Ts, ...
                rmsError,bias,'VariableNames',{'Dataset','Run','Segment','Seconds','RmseRadians','BiasRadians'})]; %#ok<AGROW>
        end
        summary = [summary;table(split,runIndex,rms(error),mean(error), ...
            rms(rawAngle-filtered),rms(rawCopy.OutputData-y),mean(full.OutputData(1:min(30,end))), ...
            'VariableNames',{'Dataset','Run','RmseRadians','BiasRadians', ...
            'FullRateRawMinusFilteredRms','ReducedRateRawMinusFilteredRms','InitialMeanRadians'})]; %#ok<AGROW>
        matrix = [full.OutputData,sin(full.OutputData)];
        matrix = matrix-mean(matrix,1);
        matrix = matrix./vecnorm(matrix);
        singular = svd(matrix,0);
        maxAngle = max(abs(full.OutputData));
        deviation = 100*(1-sin(maxAngle)/maxAngle);
        features = [features;table(split,runIndex,maxAngle,deviation,singular(1)/singular(end), ...
            'VariableNames',{'Dataset','Run','MaximumAbsAngleRadians','SineVsLinearDeviationPercent','AngleSineConditionNumber'})]; %#ok<AGROW>
        traces{splitIndex}{runIndex} = struct('TimeSeconds',t,'MeasuredFiltered',y, ...
            'Predicted',prediction,'RawDiagnostic',rawCopy.OutputData,'CommandAboveOff',u,'SmoothedMeasuredRate',speed);
        nexttile;
        plot(t,y,t,prediction,t,rawCopy.OutputData,':');
        grid on; xlabel('Seconds'); ylabel('Angle from hanging (rad)');
        title(sprintf('%s %d; RMSE %.4f rad',split,runIndex,rms(error)));
        if runIndex == 1, legend('Measured filtered','ODE','Raw diagnostic'); end
    end
    exportgraphics(figureHandle,fullfile(outputRoot,lower(split)+"_ode_overlay.png"));
    close(figureHandle);
end
writetable(summary,fullfile(outputRoot,'run_summary.csv'));
writetable(segments,fullfile(outputRoot,'segment_errors.csv'));
writetable(features,fullfile(outputRoot,'gravity_feature_conditioning.csv'));
% The identification waveforms have no settled constant-command intervals.
% Inspect the existing step hold separately; it exceeds training amplitudes.
rawStep = snapshot.stepDataset.RawRun;
step = iddata(unwrap(double(rawStep.y(:,1)))-baseline,double(rawStep.u)-offset, ...
    model.SampleTimeSeconds/factor);
step.InputName = model.Plant.InputName;
step.OutputName = model.Plant.OutputName;
step = resample(step,1,factor);
stepPrediction = compare(step,model,Inf,compareOptions('InitialCondition','z'));
stepTime = (0:numel(step.OutputData)-1)'*step.Ts;
stepCommand = max(double(rawStep.u))-offset;
stepOnset = find(step.InputData>stepCommand/2,1);
holdMask = stepTime>=stepTime(stepOnset)+settlingSeconds & ...
    abs(step.InputData-stepCommand)<.5;
stepHold = struct('Seconds',nnz(holdMask)*step.Ts,'MeasuredMeanRadians',NaN, ...
    'PredictedMeanRadians',NaN,'RmseRadians',NaN);
if any(holdMask)
    stepHold.MeasuredMeanRadians = mean(step.OutputData(holdMask));
    stepHold.PredictedMeanRadians = mean(stepPrediction.OutputData(holdMask));
    stepHold.RmseRadians = rms(step.OutputData(holdMask)-stepPrediction.OutputData(holdMask));
end
stepFigure = figure('Visible','off','Position',[0 0 1100 700]);
tiledlayout(2,1); nexttile;
plot(stepTime,step.OutputData,stepTime,stepPrediction.OutputData);
xline(stepTime(stepOnset)+settlingSeconds,':'); grid on;
legend('Measured filtered','ODE','Step onset + fitted settling time');
ylabel('Angle from hanging (rad)'); title('Saved powered step: outside identification training range');
nexttile; plot(stepTime,step.InputData);grid on;
xlabel('Seconds');ylabel('Command above motor-off (us)');
exportgraphics(stepFigure,fullfile(outputRoot,'step_ode_overlay.png'));close(stepFigure);
save(fullfile(outputRoot,'angle_audit.mat'),'summary','segments','features','traces','candidate', ...
    'baseline','offset','settlingSeconds','factor','parameters','stepHold');
disp(summary); disp(segments); disp(features);
disp(stepHold);
fprintf('Startup: first fitted settling time. Moving/quiet split: |100 ms smoothed measured rate| > 0.02 rad/s.\n');
fprintf('Command settled: no >0.5 us command change for one fitted settling time; additional anti-alias filtering can smooth edges.\n');
fprintf('These are descriptive segments, not acceptance tests. No gyro or acceleration-vector channels establish true angle here.\n');
fprintf('Saved angle audit: %s\n',outputRoot);
end
