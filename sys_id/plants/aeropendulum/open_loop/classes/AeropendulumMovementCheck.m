classdef AeropendulumMovementCheck < handle
    % Manual, bounded ESC exploration using the normal streamed-run protocol.
    properties (Access = private)
        Config
        Window
        Slider
        Status
        Trace
        LowerCommand
        UpperCommand
        DesiredCommand
        StopRequested = false
        Baseline = NaN
        LastRefresh = 0
        RefreshTimer
    end

    methods
        function obj = AeropendulumMovementCheck(cfg)
        obj.Config = cfg;
        obj.LowerCommand = double(signals.ActuatorInput.lower_limit(cfg.actuators));
        obj.UpperCommand = double(signals.ActuatorInput.upper_limit(cfg.actuators));
        obj.DesiredCommand = obj.LowerCommand;
        if numel(cfg.actuators) ~= 1 || obj.UpperCommand <= obj.LowerCommand
            error('MovementCheck:InvalidActuator', 'One ESC with a nonzero command range is required.');
        end
        end

        function rawRun = run(obj)
        obj.create_window();
        windowCleanup = onCleanup(@() obj.close_window()); %#ok<NASGU>
        obj.RefreshTimer = tic;
        protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
            obj.Config.actuators, obj.Config.outputs);
        fs = double(obj.Config.mcu.sampleRateHz);
        % Desktop UI callbacks cannot reliably refill a 20 ms command queue.
        % Keep half a second buffered; changes take effect after that queue.
        commandLeadSampleCount = max( ...
            protocol.initialCommandPrimeCount, ceil(.5 * fs));
        rawRun = acquisition.Firmware.read_interactive_hardware_run( ...
            obj.Config.mcu, protocol, obj.LowerCommand, round(60 * fs), ...
            commandLeadSampleCount, @(run) obj.command(run), ...
            @(run) obj.should_stop(run), ...
            @(run) repmat(obj.LowerCommand, round(.5 * fs), 1), ...
            'aeropendulum manual movement sanity');
        end
    end

    methods (Access = private)
        function create_window(obj)
        obj.Window = uifigure('Name', 'Aeropendulum manual movement check', ...
            'Position', [100 100 820 540], ...
            'CloseRequestFcn', @(~, ~) obj.request_stop());
        layout = uigridlayout(obj.Window, [6 1]);
        layout.RowHeight = {45, 45, 65, 40, '1x', 45};
        uilabel(layout, 'Text', sprintf( ...
            'Manual ESC range: %.0f–%.0f us. Session ends after 60 seconds.', ...
            obj.LowerCommand, obj.UpperCommand));
        uilabel(layout, 'Text', ...
            'Start hanging at rest. Clear propeller path. Commands/off have ~0.5 s queue delay plus network latency.');
        obj.Slider = uislider(layout, 'Limits', [obj.LowerCommand obj.UpperCommand], ...
            'Value', obj.LowerCommand, 'Enable', 'off', ...
            'ValueChangingFcn', @(~, event) obj.set_command(event.Value), ...
            'ValueChangedFcn', @(source, ~) obj.set_command(source.Value));
        obj.Status = uilabel(layout, 'Text', 'Connecting at motor-off...');
        axesHandle = uiaxes(layout);
        xlabel(axesHandle, 'Elapsed time (s)');
        ylabel(axesHandle, 'Angle from hanging (deg)');
        grid(axesHandle, 'on');
        obj.Trace = plot(axesHandle, NaN, NaN);
        buttons = uigridlayout(layout, [1 2]);
        uibutton(buttons, 'Text', 'MOTOR OFF', ...
            'ButtonPushedFcn', @(~, ~) obj.motor_off());
        uibutton(buttons, 'Text', 'STOP AND SAVE', ...
            'ButtonPushedFcn', @(~, ~) obj.request_stop());
        drawnow;
        end

        function set_command(obj, value)
        if obj.StopRequested || ~isfinite(obj.Baseline)
            return
        end
        obj.DesiredCommand = round(min(max(value, obj.LowerCommand), obj.UpperCommand));
        end

        function motor_off(obj)
        obj.DesiredCommand = obj.LowerCommand;
        if isvalid(obj.Slider)
            obj.Slider.Value = obj.LowerCommand;
        end
        end

        function request_stop(obj)
        obj.StopRequested = true;
        obj.motor_off();
        if isvalid(obj.Status)
            obj.Status.Text = 'Stopping; sending motor-off commands...';
        end
        end

        function command = command(obj, ~)
        command = obj.LowerCommand;
        if ~obj.StopRequested && isfinite(obj.Baseline)
            command = obj.DesiredCommand;
        end
        end

        function stop = should_stop(obj, rawRun)
        if ~isempty(rawRun.t)
            elapsed = signals.RunData.elapsed_time_seconds(rawRun.t);
            pitch = double(rawRun.y(:, 1));
            if elapsed(end) >= 59
                obj.request_stop();
            end
            if any(~isfinite(pitch))
                obj.request_stop();
            elseif elapsed(end) >= 1
                if ~isfinite(obj.Baseline)
                    obj.Baseline = median(pitch(elapsed < 1));
                    if ~obj.StopRequested
                        obj.Slider.Enable = 'on';
                    end
                end
                excursion = atan2(sin(pitch - obj.Baseline), cos(pitch - obj.Baseline));
                if max(abs(excursion)) >= deg2rad( ...
                        obj.Config.safeStep.maximumExcursionFromHangingDegrees)
                    obj.request_stop();
                    obj.Status.Text = 'Excursion limit reached; stopping at motor-off.';
                end
                obj.refresh(rawRun, elapsed, excursion);
            end
        end
        stop = obj.StopRequested;
        end

        function refresh(obj, rawRun, elapsed, excursion)
        now = toc(obj.RefreshTimer);
        if now - obj.LastRefresh < .1 || obj.StopRequested
            return
        end
        obj.LastRefresh = now;
        obj.Trace.XData = elapsed;
        obj.Trace.YData = rad2deg(excursion);
        obj.Status.Text = sprintf( ...
            'Requested %.0f us | Echo %.0f us | Pitch %.4f rad | From hanging %.2f deg', ...
            obj.DesiredCommand, double(rawRun.u(end, 1)), ...
            double(rawRun.y(end, 1)), rad2deg(excursion(end)));
        end

        function close_window(obj)
        if ~isempty(obj.Window) && isvalid(obj.Window)
            delete(obj.Window);
        end
        end
    end
end
