close all;

% 1. Compute the FFT
fs = 300;                    % Sampling frequency (Hz)
noisy_signal = noiseProfile.MeasuredOutput;
L = length(noisy_signal);
t = (0:L-1)/fs;              % Accurate time vector matching data length
Y = fft(noisy_signal);

% 2. Calculate the single-sided spectrum
P2 = abs(Y/L);
P1 = P2(1:L/2+1);
P1(2:end-1) = 2*P1(2:end-1);

% 3. Define the physical frequency vector (Hz)
frequencies_hz = fs * (0:(L/2)) / L;

%% --- DYNAMIC NOISE-FLOOR DROPOUT METHOD ---
% Isolate the upper half of the spectrum (guaranteed to be pure noise)
noise_zone_idx = frequencies_hz > (fs/4); 
noise_profile = P1(noise_zone_idx);

% Calculate the statistical ceiling of the noise floor
mean_noise = mean(noise_profile);
std_noise = std(noise_profile);
noise_ceiling = mean_noise + (3 * std_noise);

% Scan from 5 Hz onwards to find where the signal drops BELOW the noise ceiling
scan_start_idx = find(frequencies_hz >= 5, 1, 'first');
drop_idx = find(P1(scan_start_idx:end) <= noise_ceiling, 1, 'first');

if ~isempty(drop_idx)
    absolute_drop_idx = scan_start_idx + drop_idx - 1;
    fc_hz = frequencies_hz(absolute_drop_idx) + 3; % Cutoff in Hz
else
    fc_hz = 15; 
end

% Safety boundary constraint
fc_hz = min(fc_hz, (fs/2) - 5);

% CONVERT TO NORMALIZED UNITS (×π radians/sample)
fc_rad = fc_hz / (fs/2);

%% --- AUTOMATED FILTER DESIGN & APPLICATION ---
% Create the low-pass filter object using the extracted data-driven cutoff
d = designfilt('lowpassiir', ...
    'FilterOrder', 4, ...                % Matches 0.85 steepness response
    'PassbandFrequency', fc_rad, ...     % Passed dynamically from your data
    'StopbandAttenuation', 60);          % Matches your UI target

% LAUNCH THE MODERN REPLACEMENT APP
% This replaces fvtool(d) to eliminate the deprecation warning
filterAnalyzer(d);

% Apply zero-phase filtering to eliminate all phase lag / time-delay
cleaned_signal = filtfilt(d, noisy_signal);

%% --- PLOT DASHBOARD (SPECTRA AND TIME-DOMAIN TOGETHER) ---
figure; % Open a dual-panel visualization dashboard

% Subplot 1: Frequency Domain Diagnosis
subplot(1,2,1);
plot(frequencies_hz / (fs/2), P1, 'b', 'LineWidth', 1.5, 'DisplayName', 'Signal Spectrum');
hold on;
yline(noise_ceiling, ':k', 'LineWidth', 1.5, 'DisplayName', 'Est. Noise Ceiling');
xline(fc_rad, '--r', 'LineWidth', 2, 'DisplayName', sprintf('Extracted Passband (%.4f)', fc_rad));
title('Data-Driven Cutoff Target');
xlabel('Frequency (\times\pi radians/sample)');
ylabel('|P1(f)|');
xlim([0, 1.0]);
grid on;
legend('Location', 'northeast');
hold off;

% Subplot 2: Time Domain Comparison (Noisy vs Clean Overlay)
subplot(1,2,2);
plot(t, noisy_signal, 'Color', [1 0.4 0.4], 'DisplayName', 'Raw Measured Velocity'); % Light Red
hold on;
plot(t, cleaned_signal, 'g', 'LineWidth', 2, 'DisplayName', 'Cleaned Velocity');      % Bright Green
title(sprintf('Time-Domain Filter Overlay (fc = %.2f Hz)', fc_hz));
xlabel('Time (seconds)');
ylabel('Velocity (rad/s)');
grid on;
legend('Location', 'best');
hold off;
