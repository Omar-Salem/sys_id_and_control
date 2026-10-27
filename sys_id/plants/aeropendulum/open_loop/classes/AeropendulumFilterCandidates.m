classdef AeropendulumFilterCandidates
    % Finite SOS search: low-pass, spectrum-guided band-stop, and their cascades.
    methods (Static)
        function candidates = build(settings, fs, protectedBand, spectrum)
        candidates = struct('Family', {}, 'Order', {}, 'CutoffHz', {}, ...
            'NotchCenterHz', {}, 'NotchBandwidthHz', {}, 'Sections', {});
        minimumCutoff = settings.lowPassMinimumCutoffToUsefulBandRatio*protectedBand;
        if minimumCutoff < .45*fs
            cutoffs = logspace(log10(.45*fs), log10(minimumCutoff), settings.cutoffCandidateCount);
            for order = sort(unique(settings.lowPassButterworthOrders(:))).'
                for cutoff = cutoffs
                    [z, p, k] = butter(order, cutoff/(fs/2));
                    candidates(end+1) = AeropendulumFilterCandidates.make( ...
                        "Butterworth LPF", cutoff, NaN, NaN, zp2sos(z, p, k)); %#ok<AGROW>
                end
            end
        end
        lowPass = candidates;
        frequency = spectrum.FrequencyHz(:);
        power = spectrum.MeanPowerDensity(:);
        eligible = frequency > protectedBand+spectrum.FrequencyResolutionHz & frequency < .45*fs;
        if nnz(eligible) < 3
            return
        end
        % Local maxima must stand above the median out-of-band spectral floor.
        floorPower = median(power(eligible));
        [peakPower, centers] = findpeaks(power, frequency, 'SortStr', 'descend', ...
            'MinPeakDistance', 2*spectrum.FrequencyResolutionHz);
        keep = centers > protectedBand+spectrum.FrequencyResolutionHz & ...
            centers < .45*fs & peakPower >= settings.notchMinimumPeakToMedianRatio*max(floorPower, eps);
        centers = centers(keep);
        centers = centers(1:min(numel(centers), settings.notchMaximumPeakCount));
        for center = centers(:).'
            for fraction = unique(settings.notchBandwidthToCenterRatios(:)).'
                bandwidth = max(fraction*center, 2*spectrum.FrequencyResolutionHz);
                edges = center+[-.5 .5]*bandwidth;
                if edges(1) <= protectedBand || edges(2) >= .45*fs
                    continue
                end
                % A first-order Butterworth prototype gives a second-order notch.
                [z, p, k] = butter(1, edges/(fs/2), 'stop');
                actualCenter = abs(angle(z(1)))*fs/(2*pi);
                notch = AeropendulumFilterCandidates.make( ...
                    "Butterworth notch", NaN, actualCenter, bandwidth, zp2sos(z, p, k));
                candidates(end+1) = notch; %#ok<AGROW>
                for low = lowPass
                    candidates(end+1) = AeropendulumFilterCandidates.make( ...
                        "Notch + Butterworth LPF", low.CutoffHz, actualCenter, bandwidth, ...
                        [notch.Sections; low.Sections]); %#ok<AGROW>
                end
            end
        end
        end
    end

    methods (Static, Access = private)
        function candidate = make(family, cutoff, center, bandwidth, sections)
        sections = single(sections);
        for index = 1:size(sections, 1)
            sections(index, 1:3) = sections(index, 1:3)* ...
                sum(sections(index, 4:6))/sum(sections(index, 1:3));
        end
        candidate = struct('Family', family, 'Order', 2*size(sections, 1), ...
            'CutoffHz', cutoff, 'NotchCenterHz', center, ...
            'NotchBandwidthHz', bandwidth, 'Sections', sections);
        end
    end
end
