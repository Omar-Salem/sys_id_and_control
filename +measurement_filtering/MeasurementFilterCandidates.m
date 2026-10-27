classdef MeasurementFilterCandidates
    % Finite SOS search: IIR/FIR low-pass, spectrum-guided notches, and cascades.
    methods (Static)
        function candidates = build(settings, fs, protectedBand, spectrum)
        candidates = struct('Family', {}, 'Order', {}, 'CutoffHz', {}, ...
            'NotchCenterHz', {}, 'NotchBandwidthHz', {}, 'AchievedCutoffHz', {}, 'Sections', {});
        minimumCutoff = settings.lowPassMinimumCutoffToUsefulBandRatio*protectedBand;
        if minimumCutoff < .45*fs
            cutoffs = logspace(log10(.45*fs), log10(minimumCutoff), settings.cutoffCandidateCount);
            for order = sort(unique(settings.lowPassButterworthOrders(:))).'
                for cutoff = cutoffs
                    [z, p, k] = butter(order, cutoff/(fs/2));
                    candidates(end+1) = measurement_filtering.MeasurementFilterCandidates.make( ...
                        "Butterworth LPF", cutoff, NaN, NaN, zp2sos(z, p, k)); %#ok<AGROW>
                end
            end
        end
        lowPass = candidates;
        if protectedBand < .45*fs
            firCutoffs = logspace(log10(.45*fs), log10(protectedBand), settings.cutoffCandidateCount);
            for order = sort(unique(settings.lowPassFirOrders(:))).'
                for cutoff = firCutoffs
                    coefficients = fir1(order, cutoff/(fs/2), 'low');
                    candidate = measurement_filtering.MeasurementFilterCandidates.make( ...
                        "Windowed FIR LPF", cutoff, NaN, NaN, tf2sos(coefficients, 1));
                    % Odd FIR orders use a padded final SOS; report the true order.
                    candidate.Order = order;
                    candidate.AchievedCutoffHz = measurement_filtering.MeasurementFilterCandidates.achieved_cutoff(candidate.Sections, fs);
                    candidates(end+1) = candidate; %#ok<AGROW>
                end
            end
        end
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
                notch = measurement_filtering.MeasurementFilterCandidates.make( ...
                    "Butterworth notch", NaN, actualCenter, bandwidth, zp2sos(z, p, k));
                candidates(end+1) = notch; %#ok<AGROW>
                for low = lowPass
                    candidates(end+1) = measurement_filtering.MeasurementFilterCandidates.make( ...
                        "Notch + Butterworth LPF", low.CutoffHz, actualCenter, bandwidth, ...
                        [notch.Sections; low.Sections]); %#ok<AGROW>
                end
            end
        end
        end
    end

    methods (Static, Access = private)
        function cutoff = achieved_cutoff(sections, fs)
        frequency = linspace(0, fs/2, 4097).';
        response = ones(size(frequency));
        for index = 1:size(sections, 1)
            response = response.*freqz(double(sections(index, 1:3)), ...
                double(sections(index, 4:6)), frequency, fs);
        end
        index = find(abs(response) <= 1/sqrt(2), 1);
        cutoff = NaN;
        if ~isempty(index)
            cutoff = frequency(index);
        end
        end

        function candidate = make(family, cutoff, center, bandwidth, sections)
        sections = single(sections);
        for index = 1:size(sections, 1)
            sections(index, 1:3) = sections(index, 1:3)* ...
                sum(sections(index, 4:6))/sum(sections(index, 1:3));
        end
        candidate = struct('Family', family, 'Order', 2*size(sections, 1), ...
            'CutoffHz', cutoff, 'NotchCenterHz', center, ...
            'NotchBandwidthHz', bandwidth, 'AchievedCutoffHz', NaN, 'Sections', sections);
        end
    end
end
