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
noise_zone_idx = frequencies_hz > (fs/4); 
noise_profile = P1(noise_zone_idx);
mean_noise = mean(noise_profile);
std_noise = std(noise_profile);
noise_ceiling = mean_noise + (3 * std_noise);

scan_start_idx = find(frequencies_hz >= 5, 1, 'first');
drop_idx = find(P1(scan_start_idx:end) <= noise_ceiling, 1, 'first');

if ~isempty(drop_idx)
    absolute_drop_idx = scan_start_idx + drop_idx - 1;
    fc_hz = frequencies_hz(absolute_drop_idx) + 3; 
else
    fc_hz = 15; 
end
fc_hz = min(fc_hz, (fs/2) - 5);
fc_rad = fc_hz / (fs/2);

%% --- AUTOMATED FILTER DESIGN & APPLICATION ---
d = designfilt('lowpassiir', ...
    'FilterOrder', 4, ...                
    'PassbandFrequency', fc_rad, ...     
    'StopbandAttenuation', 60);          

% Launch the interactive modern app
filterAnalyzer(d);

%% --- APPLY FILTERS (OFFLINE VS ONLINE) ---
% 1. OFFLINE FILTERING (Zero-phase lag, non-causal)
offline_signal = filtfilt(d, noisy_signal);

% 2. ONLINE REAL-TIME FILTERING (Causal, introduces phase lag)
% 'filter' mimics running the mathematical equation step-by-step on a microcontroller
online_signal = filter(d, noisy_signal);


%% --- FIGURE 2: EXISTING DASHBOARD ---
figure('Name', 'Dashboard: Spectrum & Offline Cleanup');
subplot(1,2,1);
plot(frequencies_hz / (fs/2), P1, 'b', 'LineWidth', 1.5, 'DisplayName', 'Signal Spectrum');
hold on; yline(noise_ceiling, ':k', 'LineWidth', 1.5); xline(fc_rad, '--r', 'LineWidth', 2);
title('Data-Driven Cutoff Target'); xlabel('Frequency (\times\pi rad/sample)'); ylabel('|P1(f)|');
xlim([0, 1.0]); grid on; hold off;

subplot(1,2,2);
plot(t, noisy_signal, 'Color', [1 0.4 0.4], 'DisplayName', 'Raw'); hold on;
plot(t, offline_signal, 'g', 'LineWidth', 2, 'DisplayName', 'Offline (filtfilt)');
title('Offline Filter Performance (Zero-Lag)'); xlabel('Time (s)'); ylabel('Velocity (rad/s)');
grid on; legend('Location', 'best'); hold off;


%% --- NEW FIGURE 3: ONLINE REAL-TIME VS OFFLINE ANALYSIS ---
figure('Name', 'Real-Time Evaluation: Online vs Offline');
plot(t, noisy_signal, 'Color', [0.8 0.8 0.8], 'DisplayName', 'Raw Measured Velocity'); % Gray background
hold on;
plot(t, offline_signal, 'g', 'LineWidth', 2, 'DisplayName', 'Offline Perfect Baseline (filtfilt)');
plot(t, online_signal, 'b', 'LineWidth', 2, 'DisplayName', 'Online Real-Time (filter)');
hold off;

title(sprintf('Real-Time Phase Lag Analysis (Cutoff: %.2f Hz)', fc_hz));
xlabel('Time (seconds)');
ylabel('Velocity (rad/s)');
grid on;
legend('Location', 'best');
