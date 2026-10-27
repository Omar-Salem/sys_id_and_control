% =========================================================================
% PRODUCTION SCRIPT: AUTOMATED LPF DESIGN, SELECTION & ANALYSIS
% =========================================================================

% Load your signal directly from the dataset struct
y = dataset.RawRun.y;

%% 1. Configuration Parameters
Fs = 300;                   % Sampling frequency (Hz)
L = length(y);
t = (0:L-1)/Fs;             % Reconstruct time vector based on length of y
f = (0:(L/2))/L*Fs;         % Frequency vector

%% 2. Automated Cutoff Frequency (fc) Calculation
% De-trend the signal (subtract mean) to remove any 0 Hz DC spike for fc calculation
y_detrend = y - mean(y);

% Compute Magnitude Spectrum via FFT
Y = fft(y_detrend);
P2 = abs(Y/L);
P1 = P2(1:L/2+1);
P1(2:end-1) = 2*P1(2:end-1);

% Convert to Decibels (dB) for logarithmic power scaling
P1_dB = 20*log10(P1 + eps);

% Find Knee Point via L-Method (Max distance to secant line)
p1 = [f(1), P1_dB(1)];
p2 = [f(end), P1_dB(end)];

distances = zeros(size(f));
for i = 1:length(f)
    p3 = [f(i), P1_dB(i)];
    % Distance formula from point p3 to the line connecting p1 and p2
    distances(i) = abs((p2(2)-p1(2))*p3(1) - (p2(1)-p1(1))*p3(2) + p2(1)*p1(2) - p2(2)*p1(1)) / ...
        sqrt((p2(2)-p1(2))^2 + (p2(1)-p1(1))^2);
end

% Extract automated cutoff frequency
[~, knee_idx] = max(distances);
fc = f(knee_idx);

%% 3. Filter Design and Real-Time Application

% --- FIR Filter Setup (Low order to minimise lag) ---
firOrder = 7; 
b_fir = fir1(firOrder, fc/(Fs/2), 'low');
a_fir = 1;
y_fir = filter(b_fir, a_fir, y);

% --- IIR Filter Setup (Butterworth) ---
iirOrder = 2; 
[b_iir, a_iir] = butter(iirOrder, fc/(Fs/2), 'low');
y_iir = filter(b_iir, a_iir, y);


%% 4. Metric Calculations

% Base Noise Reference (RMS of variation)
rms_before = rms(y_detrend); 

% --- FIR Metrics ---
rms_fir = rms(y_fir - mean(y_fir));
noise_reduction_fir_dB = 20 * log10(rms_before / rms_fir);

fir_sample_delay = firOrder / 2;
fir_time_delay = fir_sample_delay / Fs;
fir_phase_lag_deg = rad2deg(-(2 * pi * fc / Fs) * fir_sample_delay);

% --- IIR Metrics ---
rms_iir = rms(y_iir - mean(y_iir));
noise_reduction_iir_dB = 20 * log10(rms_before / rms_iir);

[phi_iir, f_phi] = phasez(b_iir, a_iir, L, Fs);
iir_phase_lag_deg = rad2deg(interp1(f_phi, phi_iir, fc)); 

[gd_iir, f_gd] = grpdelay(b_iir, a_iir, L, Fs);
iir_sample_delay = interp1(f_gd, gd_iir, fc);
iir_time_delay = iir_sample_delay / Fs;


%% 5. Algorithmic Optimization & Filter Selection
% Rule: We want to maximize Noise Reduction while minimizing Time Delay.
% We calculate a performance score for each filter: Score = Noise_Reduction / Time_Delay
% Higher score represents a better real-time compromise.

score_fir = noise_reduction_fir_dB / (fir_time_delay + eps);
score_iir = noise_reduction_iir_dB / (iir_time_delay + eps);

if score_iir >= score_fir
    winner_text = 'IIR (Butterworth)';
    y_final = y_iir;
    winner_color = 'r';
else
    winner_text = 'FIR';
    y_final = y_fir;
    winner_color = 'b';
end


%% 6. Print Results Comparison
fprintf('\n======================= REAL-TIME FILTER ANALYSIS =======================\n');
fprintf('Automatically Calculated Cutoff (fc): %.2f Hz\n\n', fc);

fprintf('METRIC                      | FIR (Order %d)        | IIR (Order %d)\n', firOrder, iirOrder);
fprintf('----------------------------|---------------------|---------------------\n');
fprintf('Noise Reduction             | %6.2f dB           | %6.2f dB\n', noise_reduction_fir_dB, noise_reduction_iir_dB);
fprintf('Time Delay at fc            | %6.4f seconds       | %6.4f seconds\n', fir_time_delay, iir_time_delay);
fprintf('Delay in Samples at fc      | %6.1f samples       | %6.1f samples\n', fir_sample_delay, iir_sample_delay);
fprintf('Phase Lag at fc             | %6.1f degrees       | %6.1f degrees\n', fir_phase_lag_deg, iir_phase_lag_deg);
fprintf('-------------------------------------------------------------------------\n');
fprintf('AUTOMATED CHOICE            | %s (Saved to variable ''y_final'')\n', upper(winner_text));
fprintf('=========================================================================\n');


%% 7. Plotting the Comparison Results
figure;

% Plot 1: Time Domain Comparison
subplot(2,1,1);
plot(t, y, 'Color', [0.7 0.7 0.7, 0.4], 'LineWidth', 1); hold on;
plot(t, y_fir, 'b', 'LineWidth', 1.2);
plot(t, y_iir, 'r', 'LineWidth', 1.2);
% Highlight the winner with a thicker dashed line
plot(t, y_final, [winner_color '--'], 'LineWidth', 2); 

title(['Real-Time Performance: FIR vs IIR (Automated Selection: ' winner_text ')']);
xlabel('Time (seconds)');
ylabel('Amplitude');
legend('Raw Noisy Signal', sprintf('FIR (Order %d)', firOrder), sprintf('IIR (Order %d)', iirOrder), 'Automated Winner');
grid on;

% Plot 2: Frequency Domain and Cutoff Detection
subplot(2,1,2);
plot(f, P1_dB, 'k', 'LineWidth', 1.2); hold on;
xline(fc, '--r', sprintf('Calculated fc = %.1f Hz', fc), ...
    'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'right', 'LineWidth', 1.5);
title('Frequency Domain: Automated Knee-Point Cutoff Detection');
xlabel('Frequency (Hz)');
ylabel('Magnitude (dB)');
legend('Signal Power Spectrum', 'Calculated Cutoff Frequency');
grid on;
