close all;
clc;

% 1. Compute the Fast Fourier Transform (FFT)
sampling_rate_hz = 300;                    
raw_measured_velocity = noiseProfile.MeasuredOutput;
signal_length_samples = length(raw_measured_velocity);
time_vector_seconds = (0:signal_length_samples-1)/sampling_rate_hz;              
raw_fft_coefficients = fft(raw_measured_velocity);

% 2. Calculate the single-sided amplitude spectrum
two_sided_spectrum = abs(raw_fft_coefficients / signal_length_samples);
single_sided_spectrum = two_sided_spectrum(1 : signal_length_samples/2 + 1);
single_sided_spectrum(2:end-1) = 2 * single_sided_spectrum(2:end-1);

% 3. Define the physical frequency vector (Hz)
frequencies_hz = sampling_rate_hz * (0 : (signal_length_samples/2)) / signal_length_samples;

%% --- DYNAMIC NOISE-FLOOR DROPOUT METHOD ---
upper_noise_indices = frequencies_hz > (sampling_rate_hz / 4); 
isolated_high_freq_noise = single_sided_spectrum(upper_noise_indices);

mean_noise_amplitude = mean(isolated_high_freq_noise);
std_noise_amplitude = std(isolated_high_freq_noise);
statistical_noise_ceiling = mean_noise_amplitude + (3 * std_noise_amplitude);

scan_start_index = find(frequencies_hz >= 5, 1, 'first');
noise_dropout_index = find(single_sided_spectrum(scan_start_index:end) <= statistical_noise_ceiling, 1, 'first');

if ~isempty(noise_dropout_index)
    absolute_dropout_index = scan_start_index + noise_dropout_index - 1;
    calculated_cutoff_hz = frequencies_hz(absolute_dropout_index) + 3; 
else
    calculated_cutoff_hz = 15; 
end
calculated_cutoff_hz = min(calculated_cutoff_hz, (sampling_rate_hz / 2) - 5);

% Convert cutoff to normalized units (×π radians/sample) for filter parameters
normalized_passband_frequency = calculated_cutoff_hz / (sampling_rate_hz / 2);

%% --- PERFECT OFFLINE BASELINE (NON-CAUSAL) ---
filter_specs_baseline = designfilt('lowpassiir', ...
    'FilterOrder', 4, ...
    'PassbandFrequency', normalized_passband_frequency, ...
    'StopbandAttenuation', 60);
offline_true_velocity_baseline = filtfilt(filter_specs_baseline, raw_measured_velocity);

%% --- DESIGN 4 ALTERNATIVE ONLINE REAL-TIME FILTERS ---

% Option A: Original Heavy Filter (4th-order Butterworth behavior)
filter_specs_4th_order_butterworth = designfilt('lowpassiir', ...
    'FilterOrder', 4, ...
    'PassbandFrequency', normalized_passband_frequency, ...
    'StopbandAttenuation', 60);

% Option B: Lower Order Filter (2nd-order, same cutoff)
filter_specs_2nd_order_butterworth = designfilt('lowpassiir', ...
    'FilterOrder', 2, ...
    'PassbandFrequency', normalized_passband_frequency, ...
    'StopbandAttenuation', 40);

% Option C: Chebyshev Type I Filter (Allows tiny passband ripple for speed)
filter_specs_2nd_order_chebyshev = designfilt('lowpassiir', ...
    'DesignMethod', 'cheby1', ...
    'FilterOrder', 2, ...
    'PassbandFrequency', normalized_passband_frequency, ...
    'PassbandRipple', 0.5);

% Option D: Elliptic Filter (Allows ripple in both passband and stopband)
filter_specs_2nd_order_elliptic = designfilt('lowpassiir', ...
    'DesignMethod', 'ellip', ...
    'FilterOrder', 2, ...
    'PassbandFrequency', normalized_passband_frequency, ...
    'PassbandRipple', 0.5, ...
    'StopbandAttenuation', 40);

%% --- APPLY ONLINE FILTERS & CALCULATE ABSOLUTE PHASE LAG ---

% A. Original Heavy Filter Output
realtime_output_4th_order_butterworth = filter(filter_specs_4th_order_butterworth, raw_measured_velocity);
[corrA, lagsA] = xcorr(offline_true_velocity_baseline, realtime_output_4th_order_butterworth); [~, idxA] = max(corrA);
lag_ms_4th_order_butterworth = (lagsA(idxA) / sampling_rate_hz) * 1000;

% B. Low-Order Filter Output
realtime_output_2nd_order_butterworth = filter(filter_specs_2nd_order_butterworth, raw_measured_velocity);
[corrB, lagsB] = xcorr(offline_true_velocity_baseline, realtime_output_2nd_order_butterworth); [~, idxB] = max(corrB);
lag_ms_2nd_order_butterworth = (lagsB(idxB) / sampling_rate_hz) * 1000;

% C. Chebyshev Type I Filter Output
realtime_output_2nd_order_chebyshev = filter(filter_specs_2nd_order_chebyshev, raw_measured_velocity);
[corrC, lagsC] = xcorr(offline_true_velocity_baseline, realtime_output_2nd_order_chebyshev); [~, idxC] = max(corrC);
lag_ms_2nd_order_chebyshev = (lagsC(idxC) / sampling_rate_hz) * 1000;

% D. Elliptic Filter Output
realtime_output_2nd_order_elliptic = filter(filter_specs_2nd_order_elliptic, raw_measured_velocity);
[corrD, lagsD] = xcorr(offline_true_velocity_baseline, realtime_output_2nd_order_elliptic); [~, idxD] = max(corrD);
lag_ms_2nd_order_elliptic = (lagsD(idxD) / sampling_rate_hz) * 1000;

%% --- PRINT EXPLICIT BENCHMARK SUMMARY ---
fprintf('\n================ REAL-TIME ACTUATOR FILTER BENCHMARK ================\n');
fprintf('Identified Actuator Mechanical Boundary: %.2f Hz\n\n', calculated_cutoff_hz);
fprintf('Filter Architecture Structure | Order | Specific Constraints      | Absolute Time Lag\n');
fprintf('--------------------------------------------------------------------------------------\n');
fprintf('A. Heavy Butterworth Shape    |   4   | Flat Pass, 60dB Stop      | %.2f ms\n', lag_ms_4th_order_butterworth);
fprintf('B. Responsive Butterworth     |   2   | Flat Pass, 40dB Stop      | %.2f ms\n', lag_ms_2nd_order_butterworth);
fprintf('C. Chebyshev Type I Topology  |   2   | 0.5dB Allowed Pass Ripple | %.2f ms\n', lag_ms_2nd_order_chebyshev);
fprintf('D. Elliptic (Low-Latency)     |   2   | Dual Ripple, 40dB Stop    | %.2f ms\n', lag_ms_2nd_order_elliptic);
fprintf('======================================================================================\n\n');

%% --- VISUAL RECONSTRUCTION GRAPH ---
figure('Name', 'Actuator Control Optimization: Real-Time Tracking Evaluation');

% 1. Show raw noisy data as a clear background reference layer
plot(time_vector_seconds, raw_measured_velocity, 'Color', [0.85 0.85 0.85], 'LineWidth', 0.5, 'DisplayName', 'Raw Noisy Input (M-Method)');
hold on;

% 2. Show the ideal, zero-lag mathematical baseline
plot(time_vector_seconds, offline_true_velocity_baseline, 'k', 'LineWidth', 2.5, 'DisplayName', 'Ideal Zero-Lag Physical Profile');

% 3. Overlay the causal real-time filter tracks
plot(time_vector_seconds, realtime_output_4th_order_butterworth, '--r', 'LineWidth', 1.2, 'DisplayName', sprintf('A. Heavy Butterworth (%.1f ms)', lag_ms_4th_order_butterworth));
plot(time_vector_seconds, realtime_output_2nd_order_butterworth, 'Color', [1 0.5 0], 'LineWidth', 1.2, 'DisplayName', sprintf('B. Responsive Butterworth (%.1f ms)', lag_ms_2nd_order_butterworth));
plot(time_vector_seconds, realtime_output_2nd_order_chebyshev, 'm', 'LineWidth', 1.2, 'DisplayName', sprintf('C. Chebyshev Type I (%.1f ms)', lag_ms_2nd_order_chebyshev));
plot(time_vector_seconds, realtime_output_2nd_order_elliptic, 'b', 'LineWidth', 1.5, 'DisplayName', sprintf('D. Elliptic Optimized (%.1f ms)', lag_ms_2nd_order_elliptic));
hold off;

title(sprintf('Real-Time Actuator Signal Evaluation (Calculated Core Cutoff: %.1f Hz)', calculated_cutoff_hz));
xlabel('Time (seconds)');
ylabel('Shaft Velocity (rad/s)');
xlim([time_vector_seconds(1), time_vector_seconds(end)]);
grid on;
legend('Location', 'best');

% Launch the interactive mathematical analyzer app
% filterAnalyzer(filter_specs_4th_order_butterworth, ...
%                filter_specs_2nd_order_butterworth, ...
%                filter_specs_2nd_order_chebyshev, ...
%                filter_specs_2nd_order_elliptic);

%% --- EXTRA TECHNIQUE: 1ST-ORDER DISCRETE DIFFERENCE EQUATION ---
% 1. Calculate the smoothing factor alpha based on your 8 Hz data-driven cutoff
% Formula: alpha = (2*pi*fc*dt) / (2*pi*fc*dt + 1)
time_step_seconds = 1 / sampling_rate_hz;
omega_cutoff = 2 * pi * calculated_cutoff_hz;
alpha = (omega_cutoff * time_step_seconds) / (omega_cutoff * time_step_seconds + 1);

% 2. Run the causal difference equation loop (exactly how it executes on an Arduino/ESP32)
realtime_output_1st_order_discrete = zeros(size(raw_measured_velocity));
realtime_output_1st_order_discrete(1) = raw_measured_velocity(1); % Initialize

for k = 2:signal_length_samples
    % The core DSP difference equation:
    realtime_output_1st_order_discrete(k) = (alpha * raw_measured_velocity(k)) + ...
        ((1 - alpha) * realtime_output_1st_order_discrete(k-1));
end

% 3. Calculate the absolute time lag via cross-correlation
[corrE, lagsE] = xcorr(offline_true_velocity_baseline, realtime_output_1st_order_discrete); 
[~, idxE] = max(corrE);
lag_ms_1st_order_discrete = (lagsE(idxE) / sampling_rate_hz) * 1000;

% Print updating metrics to Command Window
fprintf('E. 1st-Order Discrete Loop |   1   | Alpha: %.4f smoothing   | %.2f ms\n', ...
    alpha, lag_ms_1st_order_discrete);
