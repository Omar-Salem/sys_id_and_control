classdef ThrustStandMapVerification
    properties (Constant)
        MaximumIntermediateChecks = 5
    end
    methods (Static)
        function commands = intermediate_commands(calibration)
        u=calibration.CommandLevels(:);
        y=calibration.ThrustGrams(:);
        uncertainty=calibration.UncertaintyGrams(:);
        midpoint=floor((u(1:end-1)+u(2:end))/2);
        resolved=y>ThrustStandCalibrationAcquisition.ResolvedThrustUncertaintyMultiples*uncertainty;
        informative=resolved(1:end-1) & resolved(2:end);
        usable=midpoint>u(1:end-1) & midpoint<u(2:end) & informative;
        commands=midpoint(usable);
        assert(~isempty(commands),'ThrustMap:NoIntermediateCommands', ...
            'No independent integer commands exist inside the resolved powered intervals. Prediction validation is unavailable.');
        count=min(numel(commands),ThrustStandMapVerification.MaximumIntermediateChecks);
        commands=commands(unique(round(linspace(1,numel(commands),count))));
        end

        function result = run(calibration,fit,resolution,io,path,cfg)
        commands=ThrustStandMapVerification.intermediate_commands(calibration);
        assert(isfinite(calibration.ReferenceCommandUs),'ThrustMap:MissingReference', ...
            'Prediction validation requires a measured powered reference.');
        [folder,name]=fileparts(path);
        midpointPath=fullfile(folder,[name '_readings.mat']);
        referencePath=fullfile(folder,[name '_reference.mat']);
        result=struct('Passed',false,'CommandsUs',commands,'Checks',table, ...
            'ReferenceChecks',{{}},'Acquisition',[],'Stage',"Reference before validation", ...
            'ReadingsCheckpoint',midpointPath,'ReferenceCheckpoint',referencePath);
        persist();
        check_reference();
        result.Stage="Independent intermediate readings";persist();
        fprintf('Independent prediction checks at %s us (excluded from fitting).\n',strjoin(string(commands),', '));
        result.Acquisition=ThrustStandCalibrationAcquisition.run(commands,resolution,io,midpointPath,cfg, ...
            MotorOffCommand=calibration.MotorOffCommand);
        result.Stage="Reference after validation";persist();
        check_reference();
        result.Checks=ThrustStandMapVerification.prediction_checks( ...
            calibration,fit,result.Acquisition);
        result.ErrorStatistics=ThrustStandMapVerification.error_statistics(result.Checks);
        result.Passed=all(result.Checks.Passed);
        result.Stage="Completed";persist();
        disp(result.Checks);
        fprintf('Independent prediction residuals = measured - predicted (%d commands).\n',height(result.Checks));
        disp(result.ErrorStatistics);
        if ~result.Passed
            fprintf('Independent prediction checks failed: errors exceed the combined measurement budgets. Readings saved; calibration must not be accepted.\n');
        end
            function persist()
                verificationRecord=result;
                save(path,'verificationRecord','-v7.3');
            end
            function check_reference()
                record=ThrustStandCalibrationAcquisition.run(calibration.ReferenceCommandUs,resolution,io,referencePath,cfg, ...
                    MotorOffCommand=calibration.MotorOffCommand);
                check=ThrustStandCalibrationValidation.reference_check(calibration.ReferenceThrustGrams, ...
                    calibration.ReferenceUncertaintyGrams,record.ThrustGrams(1),record.UncertaintyGrams(1));
                check.Acquisition=record;
                result.ReferenceChecks{end+1,1}=check;persist();
                fprintf('Validation reference change %.3f g; allowed %.3f g.\n',check.ChangeGrams,check.AllowedChangeGrams);
                assert(check.Passed,'ThrustMap:ReferenceDrift', ...
                    'Powered reference changed during prediction validation. Measurements saved; accepted map was not replaced.');
            end
        end

        function checks = prediction_checks(calibration,fit,validation)
        commands=validation.CommandLevels(:);
        assert(all(commands>min(calibration.CommandLevels) & commands<max(calibration.CommandLevels)) && ...
            ~any(ismember(commands,calibration.CommandLevels)),'ThrustMap:NonIndependentCommands', ...
            'Prediction checks must use independent commands strictly inside the calibrated range.');
        predicted=ppval(fit,commands)/9.80665e-3;
        predicted=predicted(:);
        measured=validation.ThrustGrams(:);
        calibrationBudget=interp1(calibration.CommandLevels,calibration.UncertaintyGrams,commands,'linear');
        allowance=calibrationBudget+validation.UncertaintyGrams(:);
        residualGrams=measured-predicted;
        errorGrams=abs(residualGrams);
        passed=isfinite(predicted) & predicted>=0 & errorGrams<=allowance;
        checks=table(commands,predicted,measured,errorGrams,allowance,passed, ...
            'VariableNames',{'CommandUs','PredictedGrams','MeasuredGrams','ErrorGrams','AllowedErrorGrams','Passed'});
        checks.ResidualGrams=residualGrams;
        checks.ResidualNewton=residualGrams*9.80665e-3;
        end

        function statistics = error_statistics(checks)
        residual=checks.MeasuredGrams-checks.PredictedGrams;
        grams=[mean(residual);mean(abs(residual));sqrt(mean(residual.^2)); ...
            max(abs(residual));std(residual)];
        statistics=table(grams,grams*9.80665e-3, ...
            'VariableNames',{'Grams','Newton'}, ...
            'RowNames',{'MeanResidualBias','MeanAbsoluteError','RMSE', ...
            'MaximumAbsoluteError','SampleResidualStd'});
        end
    end
end
