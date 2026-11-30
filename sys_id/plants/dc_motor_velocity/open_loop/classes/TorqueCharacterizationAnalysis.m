classdef TorqueCharacterizationAnalysis
    methods
        function result = run(obj, experimentResult)
        arguments
            obj
            experimentResult struct
        end

        points = obj.build_characterization_points(experimentResult.TorqueResults);
        fits = obj.fit_torque_speed_curves(points);
        sanityChecks = obj.run_sanity_checks(points, fits);
        obj.print_sanity_checks(sanityChecks);
        outputPaths = obj.build_output_paths(experimentResult);
        figureHandle = obj.plot_characterization(points, fits);
        obj.write_outputs(outputPaths, points, fits, sanityChecks, figureHandle);

        result = struct( ...
            "Points", points, ...
            "Fits", fits, ...
            "SanityChecks", sanityChecks, ...
            "FigureHandle", figureHandle, ...
            "OutputPaths", outputPaths);
        end
    end

    methods (Access = private)
        function points = build_characterization_points(obj, torqueResults)
        if isempty(torqueResults)
            points = TorqueCharacterizationAnalysis.empty_points_table();
            return
        end

        stage = string(torqueResults.Stage);
        torqueNm = torqueResults.TorqueNm;
        torqueNm(stage == "no_load") = 0;
        validMask = (stage == "no_load" | stage == "loaded") & ...
            isfinite(torqueNm) & ...
            isfinite(torqueResults.VelocityMeanRadPerSec);

        if ~any(validMask)
            points = TorqueCharacterizationAnalysis.empty_points_table();
            return
        end

        [groupId, keyStage, keyLoadStep, keySignedPwmPercent, ...
            keyDirection, keyLoadStepIndex] = findgroups( ...
            stage(validMask), ...
            string(torqueResults.LoadStep(validMask)), ...
            torqueResults.SignedPwmPercent(validMask), ...
            torqueResults.Direction(validMask), ...
            torqueResults.LoadStepIndex(validMask));

        velocity = torqueResults.VelocityMeanRadPerSec(validMask);
        velocityStd = torqueResults.VelocityStdRadPerSec(validMask);
        rowCount = max(groupId);
        rows = repmat(TorqueCharacterizationAnalysis.point_row_template(), rowCount, 1);

        for rowIndex = 1:rowCount
            groupMask = groupId == rowIndex;
            groupVelocity = velocity(groupMask);
            groupSpeed = abs(groupVelocity);
            groupTorqueNm = torqueNm(groupMask);
            groupMechanicalPowerW = groupTorqueNm .* groupSpeed;

            rows(rowIndex).Stage = keyStage(rowIndex);
            rows(rowIndex).LoadStep = keyLoadStep(rowIndex);
            rows(rowIndex).LoadStepIndex = keyLoadStepIndex(rowIndex);
            rows(rowIndex).SignedPwmPercent = keySignedPwmPercent(rowIndex);
            rows(rowIndex).Direction = keyDirection(rowIndex);
            rows(rowIndex).MassKg = keyLoadStepIndex(rowIndex);
            rows(rowIndex).TorqueNm = obj.finite_mean(groupTorqueNm);
            rows(rowIndex).TorqueStdNm = obj.finite_std(groupTorqueNm);
            rows(rowIndex).TorqueMNm = rows(rowIndex).TorqueNm * 1000;
            rows(rowIndex).TorqueStdMNm = rows(rowIndex).TorqueStdNm * 1000;
            rows(rowIndex).RepeatCount = sum(groupMask);
            rows(rowIndex).SignedVelocityMeanRadPerSec = ...
                obj.finite_mean(groupVelocity);
            rows(rowIndex).SignedVelocityStdRadPerSec = ...
                obj.finite_std(groupVelocity);
            rows(rowIndex).SpeedAbsMeanRadPerSec = obj.finite_mean(groupSpeed);
            rows(rowIndex).SpeedAbsStdRadPerSec = obj.finite_std(groupSpeed);
            rows(rowIndex).MeasurementVelocityStdMeanRadPerSec = ...
                obj.finite_mean(velocityStd(groupMask));
            rows(rowIndex).MechanicalPowerMeanW = ...
                obj.finite_mean(groupMechanicalPowerW);
            rows(rowIndex).MechanicalPowerStdW = ...
                obj.finite_std(groupMechanicalPowerW);
        end

        points = sortrows( ...
            struct2table(rows), ...
            {'SignedPwmPercent', 'TorqueNm', 'LoadStepIndex'});
        end

        function fits = fit_torque_speed_curves(obj, points)
        if isempty(points)
            fits = TorqueCharacterizationAnalysis.empty_fits_table();
            return
        end

        stage = string(points.Stage);
        signedPwmPercentages = unique(points.SignedPwmPercent);
        rows = repmat( ...
            TorqueCharacterizationAnalysis.fit_row_template(), ...
            numel(signedPwmPercentages), ...
            1);

        for rowIndex = 1:numel(signedPwmPercentages)
            signedPwmPercent = signedPwmPercentages(rowIndex);
            pointMask = points.SignedPwmPercent == signedPwmPercent & ...
                isfinite(points.TorqueNm) & ...
                isfinite(points.SpeedAbsMeanRadPerSec);
            noLoadMask = pointMask & stage == "no_load";
            loadedMask = pointMask & stage == "loaded" & ...
                points.TorqueNm > 0;
            noLoadSpeedRadPerSec = obj.finite_mean( ...
                points.SpeedAbsMeanRadPerSec(noLoadMask));
            loadedTorqueNm = points.TorqueNm(loadedMask);
            loadedSpeedRadPerSec = points.SpeedAbsMeanRadPerSec(loadedMask);

            rows(rowIndex).SignedPwmPercent = signedPwmPercent;
            rows(rowIndex).Direction = sign(signedPwmPercent);
            rows(rowIndex).PointCount = sum(pointMask);

            if ~isfinite(noLoadSpeedRadPerSec) || isempty(loadedTorqueNm)
                continue
            end

            slope = loadedTorqueNm(:) \ ...
                (loadedSpeedRadPerSec(:)-noLoadSpeedRadPerSec);
            torqueNm = [0; loadedTorqueNm(:)];
            speedRadPerSec = [noLoadSpeedRadPerSec; loadedSpeedRadPerSec(:)];
            fittedSpeed = noLoadSpeedRadPerSec + slope * torqueNm;
            residual = speedRadPerSec - fittedSpeed;
            totalDeviation = speedRadPerSec - mean(speedRadPerSec);
            residualSumSquares = sum(residual .^ 2);
            totalSumSquares = sum(totalDeviation .^ 2);

            rows(rowIndex).IsFitValid = true;
            rows(rowIndex).SlopeRadPerSecPerNm = slope;
            rows(rowIndex).NoLoadSpeedRadPerSec = noLoadSpeedRadPerSec;
            rows(rowIndex).RSquared = ...
                TorqueCharacterizationAnalysis.calculate_r_squared( ...
                residualSumSquares, ...
                totalSumSquares);

            if slope < 0 && noLoadSpeedRadPerSec > 0
                rows(rowIndex).StallTorqueNm = -noLoadSpeedRadPerSec / slope;
                rows(rowIndex).MaxPowerTorqueNm = ...
                    rows(rowIndex).StallTorqueNm / 2;
                rows(rowIndex).MaxPowerW = ...
                    rows(rowIndex).MaxPowerTorqueNm * ...
                    (noLoadSpeedRadPerSec + ...
                    slope * rows(rowIndex).MaxPowerTorqueNm);
            end
        end

        fits = sortrows(struct2table(rows), {'SignedPwmPercent'});
        end

        function checks = run_sanity_checks(obj, points, fits)
        if isempty(points)
            checks = TorqueCharacterizationAnalysis.empty_sanity_table();
            return
        end

        checkCountPerTier = 7;
        signedPwmPercentages = unique(points.SignedPwmPercent);
        rows = repmat( ...
            TorqueCharacterizationAnalysis.sanity_row_template(), ...
            checkCountPerTier * numel(signedPwmPercentages), ...
            1);
        rowIndex = 0;

        for pwmIndex = 1:numel(signedPwmPercentages)
            signedPwmPercent = signedPwmPercentages(pwmIndex);
            pointMask = points.SignedPwmPercent == signedPwmPercent;
            tierPoints = sortrows(points(pointMask, :), {'LoadStepIndex'});
            noLoadPoints = tierPoints(string(tierPoints.Stage) == "no_load", :);
            loadedPoints = tierPoints(string(tierPoints.Stage) == "loaded", :);
            fitRows = fits(fits.SignedPwmPercent == signedPwmPercent, :);

            tierChecks = [ ...
                obj.check_no_load_point(signedPwmPercent, noLoadPoints)
                obj.check_loaded_points(signedPwmPercent, loadedPoints)
                obj.check_fit_slope(signedPwmPercent, fitRows)];
            rows(rowIndex + (1:numel(tierChecks))) = tierChecks;
            rowIndex = rowIndex + numel(tierChecks);

            if isempty(noLoadPoints) || isempty(loadedPoints)
                continue
            end

            rowIndex = rowIndex + 1;
            rows(rowIndex) = obj.check_loaded_speed_below_no_load( ...
                signedPwmPercent, noLoadPoints(1, :), loadedPoints);
            if height(loadedPoints) >= 2
                tierChecks = [ ...
                    obj.check_torque_increases_with_load_steps(signedPwmPercent, loadedPoints)
                    obj.check_speed_drops_with_torque(signedPwmPercent, loadedPoints)
                    obj.check_adjacent_load_separation(signedPwmPercent, loadedPoints)];
                rows(rowIndex + (1:numel(tierChecks))) = tierChecks;
                rowIndex = rowIndex + numel(tierChecks);
            end
        end

        checks = struct2table(rows(1:rowIndex));
        end

        function row = check_no_load_point(~, signedPwmPercent, noLoadPoints)
        passed = height(noLoadPoints) == 1;
        message = sprintf( ...
            "Expected exactly one grouped no-load point; found %.0f.", ...
            height(noLoadPoints));
        if passed
            message = "No-load baseline point is present.";
        end

        row = TorqueCharacterizationAnalysis.make_sanity_row( ...
            signedPwmPercent, "no_load_point", passed, message);
        end

        function row = check_loaded_points(~, signedPwmPercent, loadedPoints)
        passed = height(loadedPoints) >= 2;
        message = sprintf( ...
            "Expected at least two loaded resistor points; found %.0f.", ...
            height(loadedPoints));
        if passed
            message = "Loaded resistor points are present.";
        end

        row = TorqueCharacterizationAnalysis.make_sanity_row( ...
            signedPwmPercent, "loaded_point_count", passed, message);
        end

        function row = check_fit_slope(~, signedPwmPercent, fitRows)
        passed = false;
        message = "Torque-speed fit is missing or invalid.";

        if height(fitRows) == 1 && fitRows.IsFitValid(1)
            passed = fitRows.SlopeRadPerSecPerNm(1) < 0;
            message = sprintf( ...
                "Torque-speed slope is %s rad/s/N*m.", ...
                reporting.NumberText.format_readably( ...
                fitRows.SlopeRadPerSecPerNm(1)));
        end

        row = TorqueCharacterizationAnalysis.make_sanity_row( ...
            signedPwmPercent, "negative_torque_speed_slope", passed, message);
        end

        function row = check_loaded_speed_below_no_load( ...
                obj, signedPwmPercent, noLoadPoint, loadedPoints)
        noLoadSpeed = noLoadPoint.SpeedAbsMeanRadPerSec(1);
        [loadedSpeed, loadedSpeedIndex] = max(loadedPoints.SpeedAbsMeanRadPerSec);
        tolerance = obj.speed_comparison_tolerance([
            noLoadPoint.SpeedAbsStdRadPerSec(1)
            loadedPoints.SpeedAbsStdRadPerSec(loadedSpeedIndex)
            ]);
        passed = loadedSpeed < noLoadSpeed - tolerance;
        message = sprintf( ...
            "Max loaded speed %s rad/s should be below no-load speed %s rad/s by more than %s rad/s.", ...
            reporting.NumberText.format_readably(loadedSpeed), ...
            reporting.NumberText.format_readably(noLoadSpeed), ...
            reporting.NumberText.format_readably(tolerance));

        row = TorqueCharacterizationAnalysis.make_sanity_row( ...
            signedPwmPercent, "loaded_speed_below_no_load", passed, message);
        end

        function row = check_torque_increases_with_load_steps( ...
                ~, signedPwmPercent, loadedPoints)
        torqueNm = loadedPoints.TorqueNm(:);
        torqueDiffs = diff(torqueNm);
        passed = all(torqueDiffs > 0);
        message = "Mean braking torque increases with resistor count.";

        if ~passed
            message = "Mean braking torque did not increase for every resistor-count step; check resistor wiring and voltage entries.";
        end

        row = TorqueCharacterizationAnalysis.make_sanity_row( ...
            signedPwmPercent, "torque_increases_with_resistor_count", passed, message);
        end

        function row = check_speed_drops_with_torque( ...
                obj, signedPwmPercent, loadedPoints)
        torquePoints = sortrows(loadedPoints, {'TorqueNm'});
        speed = torquePoints.SpeedAbsMeanRadPerSec(:);
        speedStd = torquePoints.SpeedAbsStdRadPerSec(:);
        speedDiffs = diff(speed);
        tolerances = obj.adjacent_speed_tolerances(speedStd);
        passed = all(speedDiffs <= tolerances);
        message = "Loaded speed does not increase as braking torque increases.";

        if ~passed
            message = "Loaded speed increased as computed braking torque increased; check resistor wiring, meter range, and voltage entries.";
        end

        row = TorqueCharacterizationAnalysis.make_sanity_row( ...
            signedPwmPercent, "speed_drops_with_torque", passed, message);
        end

        function row = check_adjacent_load_separation( ...
                obj, signedPwmPercent, loadedPoints)
        speed = loadedPoints.SpeedAbsMeanRadPerSec(:);
        speedStd = loadedPoints.SpeedAbsStdRadPerSec(:);
        speedDrops = -diff(speed);
        tolerances = obj.adjacent_speed_tolerances(speedStd);
        passed = all(speedDrops > tolerances);
        message = "Each stronger resistor load reduced speed beyond repeat scatter.";

        if ~passed
            message = "At least one stronger resistor load did not reduce speed beyond repeat scatter; that point may be weak for fitting.";
        end

        row = TorqueCharacterizationAnalysis.make_sanity_row( ...
            signedPwmPercent, "adjacent_load_speed_separation", passed, message);
        end

        function tolerances = adjacent_speed_tolerances(~, speedStd)
        speedStd = speedStd(:);
        speedStd(~isfinite(speedStd)) = 0;
        tolerances = max(0.25, 2 * hypot(speedStd(1:end-1), speedStd(2:end)));
        end

        function tolerance = speed_comparison_tolerance(~, speedStd)
        finiteStd = speedStd(isfinite(speedStd));
        if isempty(finiteStd)
            tolerance = 0.25;
            return
        end

        tolerance = max(0.25, 2 * norm(finiteStd(:)));
        end

        function print_sanity_checks(~, sanityChecks)
        if isempty(sanityChecks)
            return
        end

        failedChecks = sanityChecks(~sanityChecks.Passed, :);
        if isempty(failedChecks)
            fprintf("Torque characterization sanity checks passed.\n");
            return
        end

        fprintf("\nTorque characterization sanity warnings:\n");
        for rowIndex = 1:height(failedChecks)
            fprintf( ...
                "  %.4g%% PWM %s: %s\n", ...
                failedChecks.SignedPwmPercent(rowIndex), ...
                char(failedChecks.CheckName(rowIndex)), ...
                char(failedChecks.Message(rowIndex)));
        end
        end

        function outputPaths = build_output_paths(~, experimentResult)
        timestamp = experimentResult.OutputPaths.Timestamp;
        outputFolder = experimentResult.OutputFolder;
        basePath = string(fullfile(outputFolder, "dc_motor_velocity_torque_characterization"));
        suffix = "_" + timestamp;
        outputPaths = struct( ...
            "Timestamp", timestamp, ...
            "OutputFolder", outputFolder, ...
            "PointsCsvPath", basePath + suffix + ".csv", ...
            "FitsCsvPath", basePath + "_fits" + suffix + ".csv", ...
            "SanityCsvPath", basePath + "_sanity" + suffix + ".csv", ...
            "FigureFigPath", basePath + suffix + ".fig", ...
            "FigurePngPath", basePath + suffix + ".png");
        end

        function figureHandle = plot_characterization(obj, points, fits)
        figureHandle = figure( ...
            "Name", ...
            "DC motor velocity plant torque characterization", ...
            "Position", ...
            [100 100 1000 480]);

        subplot(1, 2, 1);
        hold on;
        grid on;
        xlabel("Load torque (mN*m)");
        ylabel("Speed magnitude (rad/s)");
        title("Torque-speed");

        subplot(1, 2, 2);
        hold on;
        grid on;
        xlabel("Load torque (mN*m)");
        ylabel("Mechanical power (W)");
        title("Torque-power");

        if isempty(points)
            subplot(1, 2, 1);
            text(0.5, 0.5, "No valid steady torque points", ...
                "HorizontalAlignment", "center", ...
                "Units", "normalized");
            subplot(1, 2, 2);
            text(0.5, 0.5, "No valid steady torque points", ...
                "HorizontalAlignment", "center", ...
                "Units", "normalized");
            return
        end

        signedPwmPercentages = unique(points.SignedPwmPercent);
        colors = lines(numel(signedPwmPercentages));

        for pwmIndex = 1:numel(signedPwmPercentages)
            signedPwmPercent = signedPwmPercentages(pwmIndex);
            pointMask = points.SignedPwmPercent == signedPwmPercent;
            tierPoints = sortrows(points(pointMask, :), {'TorqueNm'});
            displayName = sprintf("%+.0f%% PWM", signedPwmPercent);

            subplot(1, 2, 1);
            errorbar( ...
                tierPoints.TorqueMNm, ...
                tierPoints.SpeedAbsMeanRadPerSec, ...
                tierPoints.SpeedAbsStdRadPerSec, ...
                "o", ...
                "Color", colors(pwmIndex, :), ...
                "LineWidth", 1.2, ...
                "MarkerFaceColor", colors(pwmIndex, :), ...
                "DisplayName", displayName);
            obj.plot_fit_line(tierPoints, fits, signedPwmPercent, colors(pwmIndex, :));

            subplot(1, 2, 2);
            errorbar( ...
                tierPoints.TorqueMNm, ...
                tierPoints.MechanicalPowerMeanW, ...
                tierPoints.MechanicalPowerStdW, ...
                "s-", ...
                "Color", colors(pwmIndex, :), ...
                "LineWidth", 1.2, ...
                "MarkerFaceColor", colors(pwmIndex, :), ...
                "DisplayName", displayName);
        end

        subplot(1, 2, 1);
        legend("Location", "best");
        subplot(1, 2, 2);
        legend("Location", "best");
        end

        function plot_fit_line(~, tierPoints, fits, signedPwmPercent, color)
        if isempty(fits)
            return
        end

        fitMask = fits.SignedPwmPercent == signedPwmPercent & fits.IsFitValid;
        if ~any(fitMask)
            return
        end

        fitRow = fits(fitMask, :);
        maxTorqueNm = max(tierPoints.TorqueNm);
        if ~isfinite(maxTorqueNm) || maxTorqueNm <= 0
            return
        end

        torqueNm = linspace(0, maxTorqueNm, 100);
        speedRadPerSec = fitRow.NoLoadSpeedRadPerSec(1) + ...
            fitRow.SlopeRadPerSecPerNm(1) * torqueNm;
        plot( ...
            torqueNm * 1000, ...
            speedRadPerSec, ...
            "--", ...
            "Color", color, ...
            "LineWidth", 1.0, ...
            "HandleVisibility", "off");
        end

        function write_outputs(~, outputPaths, points, fits, sanityChecks, figureHandle)
        writetable(points, char(outputPaths.PointsCsvPath));
        writetable(fits, char(outputPaths.FitsCsvPath));
        writetable(sanityChecks, char(outputPaths.SanityCsvPath));
        savefig(figureHandle, char(outputPaths.FigureFigPath));
        saveas(figureHandle, char(outputPaths.FigurePngPath));

        fprintf("Saved torque characterization: %s\n", char(outputPaths.PointsCsvPath));
        fprintf("Saved torque characterization fits: %s\n", char(outputPaths.FitsCsvPath));
        fprintf("Saved torque characterization sanity checks: %s\n", char(outputPaths.SanityCsvPath));
        fprintf("Saved torque characterization figure: %s\n", char(outputPaths.FigurePngPath));
        end

        function value = finite_mean(~, values)
        value = mean(values(isfinite(values)));
        end

        function value = finite_std(~, values)
        value = std(values(isfinite(values)));
        end
    end

    methods (Static, Access = private)
        function row = point_row_template()
        row = struct( ...
            "Stage", "", ...
            "LoadStep", "", ...
            "LoadStepIndex", NaN, ...
            "SignedPwmPercent", NaN, ...
            "Direction", NaN, ...
            "MassKg", NaN, ...
            "TorqueNm", NaN, ...
            "TorqueStdNm", NaN, ...
            "TorqueMNm", NaN, ...
            "TorqueStdMNm", NaN, ...
            "RepeatCount", 0, ...
            "SignedVelocityMeanRadPerSec", NaN, ...
            "SignedVelocityStdRadPerSec", NaN, ...
            "SpeedAbsMeanRadPerSec", NaN, ...
            "SpeedAbsStdRadPerSec", NaN, ...
            "MeasurementVelocityStdMeanRadPerSec", NaN, ...
            "MechanicalPowerMeanW", NaN, ...
            "MechanicalPowerStdW", NaN);
        end

        function points = empty_points_table()
        points = struct2table(repmat( ...
            TorqueCharacterizationAnalysis.point_row_template(), 0, 1));
        end

        function row = fit_row_template()
        row = struct( ...
            "SignedPwmPercent", NaN, ...
            "Direction", NaN, ...
            "PointCount", 0, ...
            "IsFitValid", false, ...
            "SlopeRadPerSecPerNm", NaN, ...
            "NoLoadSpeedRadPerSec", NaN, ...
            "StallTorqueNm", NaN, ...
            "MaxPowerTorqueNm", NaN, ...
            "MaxPowerW", NaN, ...
            "RSquared", NaN);
        end

        function fits = empty_fits_table()
        fits = struct2table(repmat( ...
            TorqueCharacterizationAnalysis.fit_row_template(), 0, 1));
        end

        function row = sanity_row_template()
        row = struct( ...
            "SignedPwmPercent", NaN, ...
            "CheckName", "", ...
            "Passed", false, ...
            "Severity", "", ...
            "Message", "");
        end

        function row = make_sanity_row( ...
                signedPwmPercent, checkName, passed, message)
        severity = "warning";
        if passed
            severity = "ok";
        end

        row = struct( ...
            "SignedPwmPercent", signedPwmPercent, ...
            "CheckName", string(checkName), ...
            "Passed", passed, ...
            "Severity", severity, ...
            "Message", string(message));
        end

        function checks = empty_sanity_table()
        checks = struct2table(repmat( ...
            TorqueCharacterizationAnalysis.sanity_row_template(), 0, 1));
        end

        function rSquared = calculate_r_squared(residualSumSquares, totalSumSquares)
        if totalSumSquares <= 0
            rSquared = NaN;
            return
        end

        rSquared = 1 - residualSumSquares / totalSumSquares;
        end
    end
    methods (Static)
        function analysis = analyze_run_from_time(run, startTimeSeconds)
        sampleIndices = find(run.TimeSeconds >= startTimeSeconds);
        if isempty(sampleIndices)
            sampleIndices = numel(run.TimeSeconds);
        end

        timeSeconds = run.TimeSeconds(sampleIndices);
        velocity = run.VelocityRadPerSec(sampleIndices);
        sampleCount = numel(velocity);
        [terminalSlope, terminalSlopeStdError, terminalResidualStd, ...
            terminalDurationSeconds] = TorqueCharacterizationAnalysis.fit_velocity_slope( ...
            timeSeconds, ...
            velocity);
        slope = terminalSlope;
        slopeStdError = terminalSlopeStdError;
        terminalVelocityDrift = abs(terminalSlope) * terminalDurationSeconds;

        analysis = struct( ...
            "SampleCount", sampleCount, ...
            "StartTimeSeconds", timeSeconds(1), ...
            "VelocityMean", mean(velocity), ...
            "VelocityStd", std(velocity, 0), ...
            "VelocitySlope", slope, ...
            "VelocitySlopeStdError", slopeStdError, ...
            "TerminalVelocitySlope", terminalSlope, ...
            "TerminalVelocitySlopeStdError", terminalSlopeStdError, ...
            "TerminalVelocityDrift", terminalVelocityDrift, ...
            "TerminalVelocityDriftLimit", NaN, ...
            "TerminalVelocityResidualStd", terminalResidualStd, ...
            "VelocitySteadyStateReached", false);
        end

        function [slope, slopeStdError, residualStd, durationSeconds] = fit_velocity_slope( ...
                timeSeconds, velocity)
        slope = NaN;
        slopeStdError = NaN;
        residualStd = NaN;
        durationSeconds = NaN;
        if numel(velocity) < 2
            return
        end

        timeSeconds = timeSeconds(:) - timeSeconds(1);
        velocity = velocity(:);
        durationSeconds = timeSeconds(end) - timeSeconds(1);
        design = [timeSeconds, ones(size(timeSeconds))];
        if numel(velocity) < 3
            coefficients = design\velocity;
        else
            [coefficients, standardErrors] = lscov(design, velocity);
            slopeStdError = standardErrors(1);
        end
        slope = coefficients(1);
        if numel(velocity) < 3
            return
        end
        residual = velocity-design*coefficients;
        residualStd = std(residual, 0);
        end

    end

end
