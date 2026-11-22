classdef TorqueCharacterizationAnalysisTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function hideFigures(testCase)
        previousVisibility = get(groot, 'DefaultFigureVisible');
        existingFigures = findall(groot, 'Type', 'figure');
        testCase.addTeardown(@() set(groot, 'DefaultFigureVisible', previousVisibility));
        testCase.addTeardown(@() close(setdiff(findall(groot, 'Type', 'figure'), existingFigures)));
        set(groot, 'DefaultFigureVisible', 'off');
        end
    end

    methods (Test)
        function retainsGroupedStatisticsFitsAndArtifacts(testCase)
        experiment = testCase.experiment();
        % Nonfinite measurement scatter is excluded from its aggregate.
        experiment.TorqueResults.VelocityStdRadPerSec(1) = NaN;
        analysis = TorqueCharacterizationAnalysis();
        result = analysis.run(experiment);
        testCase.verifyEqual(height(result.Points), 6);
        testCase.verifyEqual(result.Points.RepeatCount, repmat(3, 6, 1));
        testCase.verifyEqual(result.Points.SpeedAbsStdRadPerSec, repmat(0.1, 6, 1), ...
            'AbsTol', 1e-12);
        testCase.verifyEqual(result.Points.MeasurementVelocityStdMeanRadPerSec, ...
            repmat(0.1, 6, 1), 'AbsTol', 1e-12);
        testCase.verifyEqual(result.Fits.SlopeRadPerSecPerNm, [-500; -500], 'AbsTol', 1e-10);
        testCase.verifyEqual(result.Fits.NoLoadSpeedRadPerSec, [40; 40], 'AbsTol', 1e-12);
        testCase.verifyEqual(result.Fits.StallTorqueNm, [0.08; 0.08], 'AbsTol', 1e-12);
        testCase.verifyEqual(result.Fits.MaxPowerW, [0.8; 0.8], 'AbsTol', 1e-12);
        testCase.verifyEqual(height(result.SanityChecks), 14);
        testCase.verifyTrue(all(result.SanityChecks.Passed));
        for field = ["PointsCsvPath", "FitsCsvPath", "SanityCsvPath", ...
                "FigureFigPath", "FigurePngPath"]
            testCase.verifyTrue(isfile(result.OutputPaths.(field)));
        end
        testCase.verifyEqual(result.OutputPaths.FitsCsvPath, ...
            string(fullfile(experiment.OutputFolder, ...
                'dc_motor_torque_characterization_fits_test.csv')));
        end

        function velocitySlopeUsesRegressionDegreesOfFreedom(testCase)
        time = (0:9)';
        velocity = 2+3*time+[.1;-.2;.3;-.1;.2;-.1;0;.1;-.1;.2];
        [slope, slopeError, residualStd, duration] = TorqueCharacterizationAnalysis.fit_velocity_slope(time, velocity);
        design = [time, ones(size(time))];
        coefficients = design\velocity;
        residual = velocity-design*coefficients;
        expectedError = sqrt(sum(residual.^2)/(numel(time)-2)/sum((time-mean(time)).^2));
        testCase.verifyEqual(slope, coefficients(1), 'AbsTol', 1e-12);
        testCase.verifyEqual(slopeError, expectedError, 'RelTol', 1e-12);
        testCase.verifyEqual(residualStd, std(residual), 'AbsTol', 1e-12);
        testCase.verifyEqual(duration, 9);
        end

        function shortSlopeRecordsRetainUndefinedUncertainty(testCase)
        [slope, uncertainty, scatter, duration] = TorqueCharacterizationAnalysis.fit_velocity_slope([4;5], [2;5]);
        testCase.verifyEqual(slope, 3, 'AbsTol', 1e-12);
        testCase.verifyTrue(isnan(uncertainty));
        testCase.verifyTrue(isnan(scatter));
        testCase.verifyEqual(duration, 1);
        [slope, uncertainty, scatter, duration] = TorqueCharacterizationAnalysis.fit_velocity_slope(4, 2);
        testCase.verifyTrue(all(isnan([slope,uncertainty,scatter,duration])));
        end

        function incompleteTierKeepsOnlyApplicableChecks(testCase)
        experiment = testCase.experiment();
        experiment.TorqueResults = experiment.TorqueResults( ...
            experiment.TorqueResults.LoadStepIndex == 0, :);
        analysis = TorqueCharacterizationAnalysis();
        result = analysis.run(experiment);
        testCase.verifyEqual(height(result.Points), 2);
        testCase.verifyFalse(any(result.Fits.IsFitValid));
        testCase.verifyEqual(height(result.SanityChecks), 6);
        testCase.verifyEqual(result.SanityChecks.Passed, repmat([true; false; false], 2, 1));
        end
    end

    methods (Access = private)
        function experiment = experiment(testCase)
        folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
        [direction, loadStep, repeat] = ndgrid([-1 1], 0:2, 1:3);
        direction = direction(:);
        loadStep = loadStep(:);
        repeat = repeat(:);
        stage = repmat("loaded", numel(direction), 1);
        stage(loadStep == 0) = "no_load";
        velocity = direction .* (40 - 5*loadStep + 0.1*(repeat - 2));
        rows = table(stage, "step" + loadStep, 50*direction, direction, loadStep, ...
            0.01*loadStep, velocity, 0.1*ones(size(direction)), ...
            'VariableNames', {'Stage', 'LoadStep', 'SignedPwmPercent', 'Direction', ...
                'LoadStepIndex', 'TorqueNm', 'VelocityMeanRadPerSec', 'VelocityStdRadPerSec'});
        experiment = struct('TorqueResults', rows, 'OutputFolder', folder.Folder, ...
            'OutputPaths', struct('Timestamp', "test"));
        end
    end
end
