classdef LinearRobustnessReporter
    methods
        function print_plant_structure(~, structureCheck, delayCheck)
        fprintf("Controller robustness: checking plant structure...\n");
        fprintf("  plant structure valid=%s, direct feedthrough=%s\n", ...
            string(structureCheck.Passed), ...
            string(~delayCheck.Passed));
        end

        function print_nominal_metrics(obj, metrics)
        fprintf("Controller robustness: checking nominal margins...\n");
        fprintf("  closed-loop stable=%s, GM=%s, PM=%s, Ms=%s\n", ...
            string(metrics.closedLoopStable), ...
            obj.format_db(metrics.gainMarginDb), ...
            obj.format_degrees(metrics.phaseMarginDeg), ...
            obj.format_unitless(metrics.sensitivityPeak));
        end

        function print_model_families(obj, result)
        fprintf("Controller robustness: checking %.0f identified model families...\n", ...
            result.familyCount);
        for familyIndex = 1:result.familyCount
            metrics = result.familyMetrics(familyIndex);
            fprintf("  %s: stable=%s, GM=%s, PM=%s, Ms=%s [%s]\n", ...
                result.familyNames(familyIndex), ...
                string(metrics.closedLoopStable), ...
                obj.format_db(metrics.gainMarginDb), ...
                obj.format_degrees(metrics.phaseMarginDeg), ...
                obj.format_unitless(metrics.sensitivityPeak), ...
                reporting.StatusText.pass_fail(result.familyPassed(familyIndex)));
            obj.print_margin_crossovers(metrics);
        end
        end

        function print_margin_crossovers(obj, metrics)
        fprintf("    -180 deg crossings [rad/s, GM dB]: %s\n", ...
            obj.format_margin_crossovers( ...
                metrics.gainMarginFrequenciesRadPerSecond, ...
                metrics.allGainMarginsDb, ...
                "dB"));
        fprintf("    0 dB crossings [rad/s, PM deg]: %s\n", ...
            obj.format_margin_crossovers( ...
                metrics.phaseMarginFrequenciesRadPerSecond, ...
                metrics.allPhaseMarginsDeg, ...
                "deg"));
        end

        function text = format_margin_crossovers(~, frequencies, margins, marginUnit)
        if isempty(frequencies)
            text = "none";
            return
        end

        crossings = strings(numel(frequencies), 1);
        for crossingIndex = 1:numel(frequencies)
            crossings(crossingIndex) = sprintf( ...
                "%.6g rad/s: %.1f %s", ...
                frequencies(crossingIndex), ...
                margins(crossingIndex), ...
                marginUnit);
        end
        text = strjoin(crossings, "; ");
        end

        function print_uncertainty(~, result)
        fprintf("Controller robustness: checking frequency-dependent plant uncertainty...\n");
        fprintf("  worst W*|T|=%.3f at %.3f rad/s\n", ...
            result.worstCaseIndex, ...
            result.worstCaseFrequencyRadPerSecond);
        end

        function print_disk_margins(obj, metrics)
        fprintf("Controller robustness: checking disk margins...\n");
        fprintf("  disk gain=[%s, %s], phase=+/-%s\n", ...
            obj.format_db(metrics.gainLowerDb), ...
            obj.format_db(metrics.gainUpperDb), ...
            obj.format_degrees(metrics.phaseMarginDeg));
        end

        function print_summary(~, result)
        checks = [
            result.PlantStructureCheck
            result.PlantDelayCheck
            result.NominalMarginCheck
            result.ModelFamilyCheck
            result.UncertaintyCheck
            result.DiskMarginCheck
            ];

        fprintf('\n===================================================\n');
        fprintf('    LINEAR CONTROLLER ROBUSTNESS SUMMARY            \n');
        fprintf('===================================================\n');
        fprintf('Status                    : %s\n', ...
            reporting.StatusText.pass_fail(result.ControllerIsRobust));
        fprintf('Results:\n');
        for checkIndex = 1:numel(checks)
            check = checks(checkIndex);
            fprintf("  [%s] %s -- %s\n", ...
                reporting.StatusText.pass_fail(check.Passed), ...
                char(check.Name), ...
                char(check.Context));
        end
        fprintf('===================================================\n\n');
        end

        function text = format_db(~, value)
        if isinf(value)
            if value > 0
                text = "Inf dB";
            else
                text = "-Inf dB";
            end
            return
        end
        if isnan(value)
            text = "NaN dB";
            return
        end
        text = sprintf("%.1f dB", value);
        end

        function text = format_degrees(~, value)
        if isinf(value)
            if value > 0
                text = "Inf deg";
            else
                text = "-Inf deg";
            end
            return
        end
        if isnan(value)
            text = "NaN deg";
            return
        end
        text = sprintf("%.1f deg", value);
        end

        function text = format_unitless(~, value)
        if isinf(value)
            text = "Inf";
            return
        end
        if isnan(value)
            text = "NaN";
            return
        end
        text = sprintf("%.2f", value);
        end
    end
end
