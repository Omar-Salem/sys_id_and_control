classdef TorqueCharacterizationAnalysis
    methods
        function result = run(obj, experimentResult)
        arguments
            obj
            experimentResult struct
        end

        points = obj.build_characterization_points(experimentResult.TorqueResults);
        fits = obj.fit_torque_speed_curves(points);
        outputPaths = obj.build_output_paths(experimentResult);
        figureHandle = obj.plot_characterization(points, fits);
        obj.write_outputs(outputPaths, points, fits, figureHandle);

        result = struct( ...
            "Points", points, ...
            "Fits", fits, ...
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

        [groupId, keyStage, keySignedPwmPercent, keyDirection, ...
            keyMassKg, keyTorqueNm] = findgroups( ...
            stage(validMask), ...
            torqueResults.SignedPwmPercent(validMask), ...
            torqueResults.Direction(validMask), ...
            torqueResults.MassKg(validMask), ...
            torqueNm(validMask));

        velocity = torqueResults.VelocityMeanRadPerSec(validMask);
        velocityStd = torqueResults.VelocityStdRadPerSec(validMask);
        rowCount = max(groupId);
        rows = repmat(TorqueCharacterizationAnalysis.point_row_template(), rowCount, 1);

        for rowIndex = 1:rowCount
            groupMask = groupId == rowIndex;
            groupVelocity = velocity(groupMask);
            groupSpeed = abs(groupVelocity);

            rows(rowIndex).Stage = keyStage(rowIndex);
            rows(rowIndex).SignedPwmPercent = keySignedPwmPercent(rowIndex);
            rows(rowIndex).Direction = keyDirection(rowIndex);
            rows(rowIndex).MassKg = keyMassKg(rowIndex);
            rows(rowIndex).TorqueNm = keyTorqueNm(rowIndex);
            rows(rowIndex).TorqueMNm = keyTorqueNm(rowIndex) * 1000;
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
                keyTorqueNm(rowIndex) * rows(rowIndex).SpeedAbsMeanRadPerSec;
            rows(rowIndex).MechanicalPowerStdW = ...
                abs(keyTorqueNm(rowIndex)) * rows(rowIndex).SpeedAbsStdRadPerSec;
        end

        points = sortrows( ...
            struct2table(rows), ...
            {'SignedPwmPercent', 'TorqueNm', 'MassKg'});
        end

        function fits = fit_torque_speed_curves(~, points)
        if isempty(points)
            fits = TorqueCharacterizationAnalysis.empty_fits_table();
            return
        end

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
            torqueNm = points.TorqueNm(pointMask);
            speedRadPerSec = points.SpeedAbsMeanRadPerSec(pointMask);

            rows(rowIndex).SignedPwmPercent = signedPwmPercent;
            rows(rowIndex).Direction = sign(signedPwmPercent);
            rows(rowIndex).PointCount = numel(torqueNm);

            if numel(torqueNm) < 2 || numel(unique(torqueNm)) < 2
                continue
            end

            coefficients = polyfit(torqueNm, speedRadPerSec, 1);
            fittedSpeed = polyval(coefficients, torqueNm);
            residual = speedRadPerSec - fittedSpeed;
            totalDeviation = speedRadPerSec - mean(speedRadPerSec);
            residualSumSquares = sum(residual .^ 2);
            totalSumSquares = sum(totalDeviation .^ 2);

            rows(rowIndex).IsFitValid = true;
            rows(rowIndex).SlopeRadPerSecPerNm = coefficients(1);
            rows(rowIndex).NoLoadSpeedRadPerSec = coefficients(2);
            rows(rowIndex).RSquared = ...
                TorqueCharacterizationAnalysis.calculate_r_squared( ...
                residualSumSquares, ...
                totalSumSquares);

            if coefficients(1) < 0 && coefficients(2) > 0
                rows(rowIndex).StallTorqueNm = -coefficients(2) / coefficients(1);
                rows(rowIndex).MaxPowerTorqueNm = ...
                    rows(rowIndex).StallTorqueNm / 2;
                rows(rowIndex).MaxPowerW = ...
                    rows(rowIndex).MaxPowerTorqueNm * ...
                    polyval(coefficients, rows(rowIndex).MaxPowerTorqueNm);
            end
        end

        fits = sortrows(struct2table(rows), {'SignedPwmPercent'});
        end

        function outputPaths = build_output_paths(~, experimentResult)
        timestamp = experimentResult.OutputPaths.Timestamp;
        outputFolder = experimentResult.OutputFolder;
        outputPaths = struct( ...
            "Timestamp", timestamp, ...
            "OutputFolder", outputFolder, ...
            "PointsCsvPath", string(fullfile( ...
            outputFolder, ...
            "self_balancing_torque_characterization_" + timestamp + ".csv")), ...
            "FitsCsvPath", string(fullfile( ...
            outputFolder, ...
            "self_balancing_torque_characterization_fits_" + timestamp + ".csv")), ...
            "FigureFigPath", string(fullfile( ...
            outputFolder, ...
            "self_balancing_torque_characterization_" + timestamp + ".fig")), ...
            "FigurePngPath", string(fullfile( ...
            outputFolder, ...
            "self_balancing_torque_characterization_" + timestamp + ".png")));
        end

        function figureHandle = plot_characterization(obj, points, fits)
        figureHandle = figure( ...
            "Name", ...
            "Self-balancing torque characterization", ...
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

        function write_outputs(~, outputPaths, points, fits, figureHandle)
        writetable(points, char(outputPaths.PointsCsvPath));
        writetable(fits, char(outputPaths.FitsCsvPath));
        savefig(figureHandle, char(outputPaths.FigureFigPath));
        saveas(figureHandle, char(outputPaths.FigurePngPath));

        fprintf("Saved torque characterization: %s\n", char(outputPaths.PointsCsvPath));
        fprintf("Saved torque characterization fits: %s\n", char(outputPaths.FitsCsvPath));
        fprintf("Saved torque characterization figure: %s\n", char(outputPaths.FigurePngPath));
        end

        function value = finite_mean(~, values)
        values = values(isfinite(values));
        if isempty(values)
            value = NaN;
            return
        end

        value = mean(values);
        end

        function value = finite_std(~, values)
        values = values(isfinite(values));
        if isempty(values)
            value = NaN;
            return
        end

        value = std(values);
        end
    end

    methods (Static, Access = private)
        function row = point_row_template()
        row = struct( ...
            "Stage", "", ...
            "SignedPwmPercent", NaN, ...
            "Direction", NaN, ...
            "MassKg", NaN, ...
            "TorqueNm", NaN, ...
            "TorqueMNm", NaN, ...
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
            TorqueCharacterizationAnalysis.point_row_template(), ...
            0, ...
            1));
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
            TorqueCharacterizationAnalysis.fit_row_template(), ...
            0, ...
            1));
        end

        function rSquared = calculate_r_squared(residualSumSquares, totalSumSquares)
        if totalSumSquares <= 0
            rSquared = NaN;
            return
        end

        rSquared = 1 - residualSumSquares / totalSumSquares;
        end
    end
end
