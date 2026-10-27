classdef AeropendulumFilterDesignReport
    methods (Static)
        function print(result, cfg)
        candidates = result.Candidates;
        if isempty(candidates)
            fprintf('No candidate search completed: %s\n', result.Reason);
            return
        end
        settings = cfg.measurementFilter;
        limits = cfg.validation.noiseProfile;
        fprintf('\nFilter candidates: %d designs; protected band 0 to %.3f Hz.\n', ...
            height(candidates), result.ProtectedBandUpperHz);
        fprintf('Limits: gain error <= %.3f dB; added phase lag <= %.2f deg; stable poles and unity DC gain.\n', ...
            settings.maximumPassbandLossDb, settings.maximumPhaseLagDegrees);
        fprintf('Noise limits: total RMS <= %.2f%% and in-band RMS <= %.2f%% of response span.\n', ...
            100*limits.maximumRmsNoiseToResponseSpanRatio, ...
            100*limits.maximumInBandNoiseToResponseSpanRatio);
        fprintf('Required noise headroom: %.1f%% below BOTH limits in each selected steady window/measured hold.\n', ...
            100*settings.minimumNoiseHeadroomFraction);
        fprintf('CutoffHz is the design parameter; AchievedCutoffHz is the measured FIR -3 dB frequency (NaN if not reached below Nyquist, or not an FIR candidate).\n');
        fprintf('Positive gain/phase margins are remaining budget; negative margins exceed it.\n');
        disp(candidates(:, {'Family', 'Order', 'CutoffHz', 'AchievedCutoffHz', 'NotchCenterHz', 'NotchBandwidthHz', 'StableAndUnityDc', 'GainErrorDb', ...
            'GainMarginDb', 'PhaseLagDegrees', 'PhaseMarginDegrees', 'Accepted'}));

        fprintf('Replay results: RMS ratios below are percentages of response span.\n');
        fprintf('Headroom = 100*(1 - measured/limit); negative headroom exceeds the validation limit.\n');
        fprintf('Reserve margin is headroom minus the required %.1f%%, in percentage points.\n', ...
            100*settings.minimumNoiseHeadroomFraction);
        if ~result.ClampedMeasured
            fprintf('Clamped holds: NOT MEASURED; acceptance covers recorded free-step evidence only.\n');
        end
        fprintf('NaN noise values mean NOT EVALUATED because the dynamics constraints failed.\n');
        noise = candidates(:, {'Family', 'Order', 'CutoffHz', 'AchievedCutoffHz', 'NotchCenterHz', 'NotchBandwidthHz', 'ReplayEvaluated', 'SignalClean', ...
            'WindowsResolved', 'ClampedClean'});
        noise.WorstRmsPercent = 100*candidates.WorstRmsNoiseRatio;
        noise.WorstInBandPercent = 100*candidates.WorstInBandNoiseRatio;
        noise.RmsHeadroomPercent = candidates.RmsHeadroomPercent;
        noise.InBandHeadroomPercent = candidates.InBandHeadroomPercent;
        noise.ReserveMarginPercentagePoints = candidates.ReserveMarginPercentagePoints;
        noise.Accepted = candidates.Accepted;
        noise.FailedConditions = candidates.FailedConditions;
        % Skipped checks must not be presented as failed measurements.
        noise.SignalClean(~noise.ReplayEvaluated) = NaN;
        noise.WindowsResolved(~noise.ReplayEvaluated) = NaN;
        disp(noise);
        end
    end
end
