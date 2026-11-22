classdef DcMotorReferenceUiTest < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function hideFigures(testCase)
        setup_sys_id_paths;
        visibility=get(groot,'DefaultFigureVisible');
        figures=findall(groot,'Type','figure');
        set(groot,'DefaultFigureVisible','off');
        testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
        testCase.addTeardown(@() close(setdiff(findall(groot,'Type','figure'),figures)));
        end
    end

    methods (Test)
        function sliderAndStopPublishReferenceCommands(testCase)
        ui=DcMotorReferenceUi.make_reference_control_ui(0,[-20 20]);
        ui.slider.Value=5;
        ui.slider.Callback(ui.slider,[]);
        testCase.verifyEqual(getappdata(ui.figure,'referenceVelocityRadPerSec'),5);
        testCase.verifyEqual(string(ui.valueLabel.String),"5.00");
        stop=findobj(ui.figure,'Style','pushbutton','String','Stop');
        stop.Callback(stop,[]);
        testCase.verifyTrue(getappdata(ui.figure,'stopRequested'));
        end

        function telemetryAlignsReferenceChangesWithReceivedSamples(testCase)
        ui=DcMotorReferenceUi.make_live_telemetry_ui([-20 20],0);
        boundary=DcMotorReferenceUi.sample_boundary_time_seconds(3,10);
        DcMotorReferenceUi.update_reference_trace(ui.referenceLine,boundary,5,boundary);
        count=DcMotorReferenceUi.update_live_velocity_plot(ui,[1;2;3;4;5],5,0,10);
        testCase.verifyEqual(count,5);
        [time,velocity]=getpoints(ui.velocityLine);
        testCase.verifyEqual(time(:),(0:4)'/10);
        testCase.verifyEqual(velocity(:),(1:5)');
        testCase.verifyEqual(ui.referenceLine.XData,[0 .3 .3 .4],'AbsTol',1e-12);
        testCase.verifyEqual(ui.referenceLine.YData,[0 0 5 5]);
        testCase.verifyEqual(DcMotorReferenceUi.latest_sample_time_seconds(0,10),0);
        end
    end
end
