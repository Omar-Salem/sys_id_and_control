classdef DcMotorVelocityReferenceUi
    methods (Static)
        function update_reference_control(controlFigure, valueLabel, referenceVelocity)
        if ~isvalid(controlFigure) || ~isvalid(valueLabel)
            return
        end

        setappdata(controlFigure, "referenceVelocityRadPerSec", referenceVelocity);
        valueLabel.String = sprintf("%.2f", referenceVelocity);
        end

        function telemetryUi = make_live_telemetry_ui(referenceLimits, initialReferenceVelocity)
        telemetryUi.figure = figure( ...
            Name="Closed-loop controller performance", ...
            NumberTitle="off",Position=[100 100 1100 560]);
        telemetryUi.axes = axes(Parent=telemetryUi.figure,Position=[.08 .29 .55 .61]);
        telemetryUi.summary=annotation(telemetryUi.figure,"textbox",[.68 .05 .30 .75], ...
            HorizontalAlignment="left",VerticalAlignment="top",FontSize=11, ...
            EdgeColor="none",Interpreter="none", ...
            String="");
        setappdata(telemetryUi.figure,"stopRequested",false);
        setappdata(telemetryUi.figure,"referenceVelocityRadPerSec",initialReferenceVelocity);
        uicontrol(Parent=telemetryUi.figure,Style="text",Units="normalized", ...
            Position=[.08 .16 .40 .04],String="Reference velocity (rad/s)", ...
            HorizontalAlignment="left");
        telemetryUi.valueLabel=uicontrol(Parent=telemetryUi.figure,Style="text", ...
            Units="normalized",Position=[.48 .16 .15 .04], ...
            String=sprintf('%.2f',initialReferenceVelocity),HorizontalAlignment="right");
        controlFigure=telemetryUi.figure;
        valueLabel=telemetryUi.valueLabel;
        telemetryUi.slider=uicontrol(Parent=controlFigure,Style="slider",Units="normalized", ...
            Position=[.08 .09 .43 .05],Min=referenceLimits(1),Max=referenceLimits(2), ...
            Value=initialReferenceVelocity,Callback=@(source,~) ...
            DcMotorVelocityReferenceUi.update_reference_control(controlFigure,valueLabel,source.Value));
        telemetryUi.sliderListener=addlistener(telemetryUi.slider,"ContinuousValueChange", ...
            @(source,~) DcMotorVelocityReferenceUi.update_reference_control( ...
            controlFigure,valueLabel,source.Value));
        uicontrol(Parent=controlFigure,Style="pushbutton",Units="normalized", ...
            Position=[.54 .08 .09 .07],String="Stop", ...
            Callback=@(~,~) setappdata(controlFigure,"stopRequested",true));
        telemetryUi.visibleHistorySeconds = 30;
        hold(telemetryUi.axes, "on");
        grid(telemetryUi.axes, "on");
        xlim(telemetryUi.axes, [0 telemetryUi.visibleHistorySeconds]);
        ylim(telemetryUi.axes, referenceLimits + [-1 1]);
        xlabel(telemetryUi.axes, "Time (s)");
        ylabel(telemetryUi.axes, "Velocity (rad/s)");
        title(telemetryUi.axes, "Closed-loop velocity response");

        telemetryUi.velocityLine = animatedline( ...
            telemetryUi.axes, ...
            Color=[0 0.4470 0.7410], ...
            LineWidth=1.2);
        telemetryUi.referenceLine = plot( ...
            telemetryUi.axes, ...
            [0 0], ...
            [initialReferenceVelocity initialReferenceVelocity], ...
            Color=[0.8500 0.3250 0.0980], ...
            LineStyle="--", ...
            LineWidth=1.0);
        telemetryUi.referenceLine.UserData = struct( ...
            "changeTimes", 0, ...
            "changeValues", initialReferenceVelocity, ...
            "latestTime", 0);
        legend( ...
            telemetryUi.axes, ...
            ["measured velocity", "reference velocity"], ...
            Location="best");
        end

        function plottedSampleCount = update_live_velocity_plot( ...
            telemetryUi, velocityRadPerSec, timeSeconds, referenceRadPerSec, plottedSampleCount)
        receivedSampleCount=numel(velocityRadPerSec);
        if receivedSampleCount <= plottedSampleCount
            return
        end

        newSampleIndices = (plottedSampleCount + 1):receivedSampleCount;
        newTimes=timeSeconds(newSampleIndices);
        newVelocityRadPerSec = velocityRadPerSec(newSampleIndices);
        addpoints(telemetryUi.velocityLine, newTimes, newVelocityRadPerSec(:));
        for index=newSampleIndices
            DcMotorVelocityReferenceUi.update_reference_trace(telemetryUi.referenceLine, ...
                timeSeconds(index),referenceRadPerSec(index),timeSeconds(index));
        end
        latestTimeSeconds = timeSeconds(end);
        DcMotorVelocityReferenceUi.extend_reference_trace(telemetryUi.referenceLine, latestTimeSeconds);
        if latestTimeSeconds > telemetryUi.visibleHistorySeconds
            xlim( ...
                telemetryUi.axes, ...
                [latestTimeSeconds - telemetryUi.visibleHistorySeconds, latestTimeSeconds]);
        end

        plottedSampleCount = receivedSampleCount;
        drawnow limitrate;
        end

        function show_performance(ui,result)
        if ~isvalid(ui.figure), return; end
        ui.slider.Enable="off";
        lag="Not resolved from this run";
        if isfinite(result.TrackingLagSeconds)
            lag=compose("≈%.0f ms (%.0f ms grid)",1000*result.TrackingLagSeconds, ...
                1000*result.MedianTelemetryIntervalSeconds);
            if result.LagAtSearchLimit, lag=lag+" (search limit)"; end
        end
        ui.summary.String=sprintf(['TRAJECTORY TRACKING\n\n' ...
            'Within ±%.2f rad/s\nfor %.1f%% of the run\n' ...
            'Tolerance: %.1f%% of operating speed span\n\n' ...
            'Normalized RMS error   %.2f%%\nRMS speed error   %.3g rad/s\n' ...
            '95%% of error below   %.3g rad/s\nAverage speed error   %.3g rad/s\n\n' ...
            'Tracking lag   %s\nActuator at limit   %.1f%% of run\n\n' ...
            'Run duration   %.1f s\nIAE   %.3g rad\n\n' ...
            'Error metrics include every reference change.\nLag is diagnostic; errors are never shifted.'], ...
            result.TrackingToleranceRadPerSec,result.InTolerancePercent,100*result.TrackingBandFraction, ...
            result.NormalizedRmsePercent,result.TrackingRmseRadPerSec, ...
            result.AbsoluteErrorP95RadPerSec,result.AverageAbsoluteErrorRadPerSec, ...
            lag,result.SaturationPercent,result.DurationSeconds,result.IAE);
        title(ui.axes,"Recorded closed-loop response");
        xlim(ui.axes,[0 result.DurationSeconds]);
        drawnow;
        end

        function update_reference_trace( ...
            referenceLine, changeTimeSeconds, referenceVelocity, latestTimeSeconds)
        if ~isvalid(referenceLine)
            return
        end

        referenceTrace = referenceLine.UserData;
        changeTimeSeconds = max( ...
            changeTimeSeconds, ...
            referenceTrace.changeTimes(end));

        if referenceVelocity ~= referenceTrace.changeValues(end)
            referenceTrace.changeTimes(end + 1, 1) = changeTimeSeconds;
            referenceTrace.changeValues(end + 1, 1) = referenceVelocity;
        end

        referenceTrace.latestTime = max([ ...
            referenceTrace.latestTime, ...
            latestTimeSeconds, ...
            changeTimeSeconds]);
        DcMotorVelocityReferenceUi.redraw_reference_trace(referenceLine, referenceTrace);
        end

        function extend_reference_trace(referenceLine, latestTimeSeconds)
        if ~isvalid(referenceLine)
            return
        end

        referenceTrace = referenceLine.UserData;
        referenceTrace.latestTime = max( ...
            referenceTrace.latestTime, ...
            latestTimeSeconds);
        DcMotorVelocityReferenceUi.redraw_reference_trace(referenceLine, referenceTrace);
        end

        function redraw_reference_trace(referenceLine, referenceTrace)
        changeTimes = referenceTrace.changeTimes(:);
        changeValues = referenceTrace.changeValues(:);
        latestTime = max(referenceTrace.latestTime, changeTimes(end));
        plotPointCount = 2 * numel(changeTimes);
        plotTimes = zeros(plotPointCount, 1);
        plotValues = zeros(plotPointCount, 1);

        plotTimes(1) = changeTimes(1);
        plotValues(1) = changeValues(1);
        writeIndex = 1;

        for changeIndex = 2:numel(changeTimes)
            plotTimes(writeIndex + 1) = changeTimes(changeIndex);
            plotValues(writeIndex + 1) = changeValues(changeIndex - 1);
            plotTimes(writeIndex + 2) = changeTimes(changeIndex);
            plotValues(writeIndex + 2) = changeValues(changeIndex);
            writeIndex = writeIndex + 2;
        end

        plotTimes(end) = latestTime;
        plotValues(end) = changeValues(end);
        referenceLine.XData = plotTimes;
        referenceLine.YData = plotValues;
        referenceLine.UserData = referenceTrace;
        end

    end
end
