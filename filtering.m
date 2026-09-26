% 1. Compute the FFT
fs = 300;                    % Sampling frequency (Hz)
t = 0 : 1/fs : 1;  
noisy_signal=noiseProfile.MeasuredOutput
L = length(noisy_signal);
Y = fft(noisy_signal);

% 2. Calculate the two-sided spectrum, then the single-sided spectrum
P2 = abs(Y/L);
P1 = P2(1:L/2+1);
P1(2:end-1) = 2*P1(2:end-1);

% 3. Define the frequency vector based on your sampling rate
frequencies = fs * (0:(L/2)) / L;

% 4. Plot the Spectrum
figure;
plot(frequencies, P1, 'LineWidth', 1.5);
title('Single-Sided Amplitude Spectrum of Noisy Signal');
xlabel('Frequency (Hz)');
ylabel('|P1(f)|');
grid on;
