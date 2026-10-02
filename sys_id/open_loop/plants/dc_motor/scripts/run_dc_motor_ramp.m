%% Phase lag approaching 180 degrees — animated GIF
clear; close all; clc;

% ---------------------------------------------------------
% Signal
% ---------------------------------------------------------
fs = 1000;
t = 0:1/fs:3;

f = 1;                    % Hz
omega = 2*pi*f;

input = sin(omega*t);

% Final delay: 172.8 degrees at 1 Hz
maxDelay = 0.48;          % seconds

% ---------------------------------------------------------
% GIF settings
% ---------------------------------------------------------
gifFile = 'phase_lag_180.gif';

nFrames = 120;
frameDelay = 0.025;       % seconds between GIF frames

% ---------------------------------------------------------
% Figure
% ---------------------------------------------------------
figure('Color','k');

ax = axes('Color','k');
hold(ax,'on');

textColor = [0.9 0.9 0.9];
gridColor = [0.35 0.35 0.35];

% Input signal
hInput = plot(ax, t, input, ...
    'LineWidth',2.5);

% Output signal
hOutput = plot(ax, t, input, ...
    'LineWidth',2.5);

% Zero reference
yline(ax, 0, '--', ...
    'Color',gridColor, ...
    'LineWidth',1);

% ---------------------------------------------------------
% Axes
% ---------------------------------------------------------
xlabel('Time [s]');
ylabel('Amplitude');

xlim([0 3]);
ylim([-1.35 1.4]);

set(ax, ...
    'XColor',textColor, ...
    'YColor',textColor, ...
    'GridColor',gridColor, ...
    'FontSize',11);

grid(ax,'on');

% ---------------------------------------------------------
% Animation + GIF export
% ---------------------------------------------------------
for k = 1:nFrames

    % Smoothly increase delay
    progress = k/nFrames;
    progress = progress^1.5;

    delay = maxDelay * progress;

    % Delayed output
    output = sin(omega*(t-delay));

    set(hOutput, ...
        'YData',output);

    % Remove previous annotation
    delete(findall(ax,'Tag','lagAnnotation'));

    % Current phase lag
    phaseLag = omega*delay * 180/pi;

    % Show annotation near the end
    % if progress > 0.65
    % 
    %     text(1.5, 1.18, ...
    %         sprintf('PHASE LAG \\approx %.0f^\\circ',phaseLag), ...
    %         'Color',textColor, ...
    %         'FontSize',12, ...
    %         'FontWeight','bold', ...
    %         'HorizontalAlignment','center', ...
    %         'Tag','lagAnnotation');
    % 
    % end

    drawnow;

    % -----------------------------------------------------
    % Capture frame
    % -----------------------------------------------------
    frame = getframe(gcf);
    im = frame2im(frame);
    [A,map] = rgb2ind(im,256);

    if k == 1
        imwrite(A,map,gifFile, ...
            'gif', ...
            'LoopCount',Inf, ...
            'DelayTime',frameDelay);
    else
        imwrite(A,map,gifFile, ...
            'gif', ...
            'WriteMode','append', ...
            'DelayTime',frameDelay);
    end

    pause(frameDelay);
end

% Hold final frame
pause(2);

disp(['GIF saved as: ', fullfile(pwd,gifFile)]);