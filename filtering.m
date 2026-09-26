close all;

% 1. Compute the FFT
fs = 300;                    % Sampling frequency (Hz)
noisy_signal = noiseProfile.MeasuredOutput;
L = length(noisy_signal);
Y = fft(noisy_signal);

% 2. Calculate the single-sided spectrum
P2 = abs(Y/L);
P1 = P2(1:L/2+1);
P1(2:end-1) = 2*P1(2:end-1);

% 3. Define the frequency vector
frequencies = fs * (0:(L/2)) / L;

%% --- NOISE-FLOOR DROPOUT METHOD ---
% 1. Isolate the upper half of the spectrum (guaranteed to be pure noise)
noise_zone_idx = frequencies > (fs/4); % Frequencies > 75 Hz
noise_profile = P1(noise_zone_idx);

% 2. Calculate the statistical ceiling of the noise floor
mean_noise = mean(noise_profile);
std_noise = std(noise_profile);
noise_ceiling = mean_noise + (3 * std_noise); % 3-sigma statistical limit

% 3. Scan from 5 Hz onwards to find where the signal drops BELOW the noise ceiling
% We start at 5 Hz to skip the massive 0 Hz DC peak down-slope
scan_start_idx = find(frequencies >= 5, 1, 'first');
drop_idx = find(P1(scan_start_idx:end) <= noise_ceiling, 1, 'first');

if ~isempty(drop_idx)
    % Map back to the absolute index
    absolute_drop_idx = scan_start_idx + drop_idx - 1;
    % Add a 3 Hz guard band so we don't clip any true trailing dynamics
    fc_data = frequencies(absolute_drop_idx) + 3;
else
    fc_data = 15; % Intelligent fallback
end

% Safety check: boundary constraint
fc_data = min(fc_data, (fs/2) - 5);

%% 4. Plot the Spectrum with Noise-Floor Cutoff Visuals
max_amp = max(P1);
figure;
plot(frequencies, P1, 'b', 'LineWidth', 1.5, 'DisplayName', 'Signal Spectrum');
hold on;

% Plot the calculated statistical noise ceiling line
yline(noise_ceiling, ':k', 'LineWidth', 1.5, 'DisplayName', 'Est. Noise Ceiling');

% Add a Shaded Region for the Calculated Filter Passband
x_region = [0, fc_data, fc_data, 0];
y_region = [0, 0, max_amp*1.1, max_amp*1.1];
patch(x_region, y_region, 'g', 'FaceAlpha', 0.1, 'EdgeColor', 'none', 'DisplayName', 'Calculated Passband');

% Add a Vertical Dashed Line for the Cutoff Frequency
xline(fc_data, '--r', 'LineWidth', 2, 'DisplayName', sprintf('Noise-Floor Cutoff (%.1f Hz)', fc_data));

%% --- PLOT ADJUSTMENTS ---
title('Single-Sided Amplitude Spectrum with Noise-Floor Dropout');
xlabel('Frequency (Hz)');
ylabel('|P1(f)|');
xlim([0, fs/2]);             
ylim([0, max_amp*1.1]);       
grid on;
legend('Location', 'northeast');
hold off;
