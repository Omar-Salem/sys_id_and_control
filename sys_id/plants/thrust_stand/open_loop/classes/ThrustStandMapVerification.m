classdef ThrustStandMapVerification
    properties (Constant)
        MaximumIntermediateChecks = 5
    end
    methods (Static)
        function commands = intermediate_commands(calibration)
        u=calibration.CommandLevels(:);
        y=calibration.ThrustGrams(:);
        resolutionAllowance=calibration.ResolutionAllowanceGrams(:);
        midpoint=floor((u(1:end-1)+u(2:end))/2);
        resolved=y>ThrustStandCalibrationAcquisition.ResolvedThrustResolutionMultiples*resolutionAllowance;
        informative=resolved(1:end-1) & resolved(2:end);
        usable=midpoint>u(1:end-1) & midpoint<u(2:end) & informative;
        commands=midpoint(usable);
        assert(~isempty(commands),'ThrustMap:NoIntermediateCommands', ...
            'No independent integer commands exist inside the resolved powered intervals. Prediction validation is unavailable.');
        count=min(numel(commands),ThrustStandMapVerification.MaximumIntermediateChecks);
        commands=commands(unique(round(linspace(1,numel(commands),count))));
        end

        function result = run(calibration,fit,resolution,path,cfg,fastValidation)
        commands=ThrustStandMapVerification.intermediate_commands(calibration);
        reference=calibration.ReferenceCommandUs;
        assert(isfinite(reference),'ThrustMap:MissingReference','A measured powered reference command is required.');
        [folder,name]=fileparts(path);
        midpointPath=fullfile(folder,[name '_readings.mat']);
        beforePath=fullfile(folder,[name '_reference_before.mat']);
        afterPath=fullfile(folder,[name '_reference_after.mat']);
        result=struct('Passed',false,'CommandsUs',commands,'Checks',table, ...
            'ReferenceChecks',{{}},'ReferenceBefore',[],'ReferenceAfter',[], ...
            'Acquisition',[],'Stage',"Reference before validation");
        persist();
        result.ReferenceBefore=ThrustStandCalibrationAcquisition.run(reference,resolution,beforePath,cfg, ...
            calibration.MotorOffCommand,fastValidation);
        result.Stage="Independent intermediate readings";persist();
        fprintf('Independent command/voltage checks: %s us, target supply %.3f V.\n', ...
            strjoin(string(commands),', '),fastValidation.TargetVoltageVolts);
        result.Acquisition=ThrustStandCalibrationAcquisition.run(commands,resolution,midpointPath,cfg, ...
            calibration.MotorOffCommand,fastValidation);
        result.Stage="Reference after validation";persist();
        result.ReferenceAfter=ThrustStandCalibrationAcquisition.run(reference,resolution,afterPath,cfg, ...
            calibration.MotorOffCommand,fastValidation);
        beforeVoltage=result.ReferenceBefore.BusVoltageVolts(1);
        afterVoltage=result.ReferenceAfter.BusVoltageVolts(1);
        predicted=ThrustStandThrustMap.evaluate(reference,[beforeVoltage;afterVoltage],fit)/ThrustStandThrustMap.NewtonPerGram;
        measured=[result.ReferenceBefore.ThrustGrams(1);result.ReferenceAfter.ThrustGrams(1)];
        % Compare drift after accounting for the actual voltage change, and
        % independently require both reference predictions to meet the budget.
        expectedAfter=measured(1)+predicted(2)-predicted(1);
        check=ThrustStandCalibrationValidation.reference_check(expectedAfter, ...
            result.ReferenceAfter.ThrustGrams(1),cfg.manualThrustMap.maximumThrustErrorGrams);
        check.MeasuredVoltageVolts=[beforeVoltage;afterVoltage];
        check.PredictedGrams=predicted;
        check.PredictionErrorsGrams=abs(measured-predicted);
        check.Passed=check.Passed && all(check.PredictionErrorsGrams<=cfg.manualThrustMap.maximumThrustErrorGrams);
        result.ReferenceChecks={check};
        result.Checks=ThrustStandMapVerification.prediction_checks(calibration,fit,result.Acquisition);
        result.ErrorStatistics=ThrustStandMapVerification.error_statistics(result.Checks);
        result.Passed=check.Passed && all(result.Checks.Passed);
        result.Stage="Completed";persist();
        disp(result.Checks);disp(result.ErrorStatistics);
            function persist()
                verificationRecord=result;
                save(path,'verificationRecord','-v7.3');
            end
        end

        function checks = prediction_checks(calibration,fit,validation)
        commands=validation.CommandLevels(:);
        assert(all(commands>min(calibration.CommandLevels) & commands<max(calibration.CommandLevels)) && ...
            ~any(ismember(commands,calibration.CommandLevels)),'ThrustMap:NonIndependentCommands', ...
            'Prediction checks must use independent commands strictly inside the calibrated range.');
        predicted=ThrustStandThrustMap.evaluate(commands,validation.BusVoltageVolts(:),fit)/ThrustStandThrustMap.NewtonPerGram;
        predicted=predicted(:);
        measured=validation.ThrustGrams(:);
        allowance=repmat(calibration.Config.manualThrustMap.maximumThrustErrorGrams,numel(commands),1);
        residualGrams=measured-predicted;
        errorGrams=abs(residualGrams);
        passed=isfinite(predicted) & predicted>=0 & errorGrams<=allowance;
        checks=table(commands,validation.BusVoltageVolts(:),predicted,measured,errorGrams,allowance,passed, ...
            'VariableNames',{'CommandUs','MeasuredVoltageVolts','PredictedGrams','MeasuredGrams','ErrorGrams','AllowedErrorGrams','Passed'});
        checks.ResidualGrams=residualGrams;
        checks.ResidualNewton=residualGrams*ThrustStandThrustMap.NewtonPerGram;
        end

        function statistics = error_statistics(checks)
        residual=checks.MeasuredGrams-checks.PredictedGrams;
        grams=[mean(residual);mean(abs(residual));sqrt(mean(residual.^2)); ...
            max(abs(residual));std(residual)];
        statistics=table(grams,grams*ThrustStandThrustMap.NewtonPerGram, ...
            'VariableNames',{'Grams','Newton'}, ...
            'RowNames',{'MeanResidualBias','MeanAbsoluteError','RMSE', ...
            'MaximumAbsoluteError','SampleResidualStd'});
        end
    end
end
