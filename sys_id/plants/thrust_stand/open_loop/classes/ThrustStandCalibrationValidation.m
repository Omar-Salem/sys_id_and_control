classdef ThrustStandCalibrationValidation
    methods (Static)
        function check = reference_check(expected,expectedUncertainty,actual,actualUncertainty)
        validateattributes([expected actual],{'numeric'},{'finite','nonnegative'});
        validateattributes([expectedUncertainty actualUncertainty],{'numeric'},{'finite','positive'});
        change=abs(actual-expected);
        allowed=expectedUncertainty+actualUncertainty;
        check=struct('Passed',change<=allowed,'ExpectedGrams',expected,'MeasuredGrams',actual, ...
            'ChangeGrams',change,'AllowedChangeGrams',allowed);
        end

        function result = assess(commands,thrust,options)
        arguments
            commands
            thrust
            options.MeasurementResolutionGrams (1,1) double {mustBeNonnegative,mustBeFinite} = 0
        end
        validateattributes(commands,{'numeric'},{'vector','finite','increasing','nonempty'});
        validateattributes(thrust,{'numeric'},{'vector','finite','nonnegative','numel',numel(commands)});
        commands=double(commands(:));thrust=double(thrust(:));
        tolerance=max(options.MeasurementResolutionGrams,32*eps(max(1,max(thrust))));
        starts=1;
        for k=2:numel(thrust)
            if abs(thrust(k)-thrust(starts(end)))>tolerance
                starts(end+1,1)=k;
            end
        end
        ends=[starts(2:end)-1;numel(thrust)];
        count=ends-starts+1;
        % Ignore the motor-off deadzone and a terminal saturation plateau.
        plateau=thrust(starts)>tolerance & count>=3 & ends<numel(thrust);
        positivePlateaus=table(commands(starts(plateau)),commands(ends(plateau)), ...
            count(plateau),thrust(starts(plateau)), ...
            'VariableNames',{'StartCommandUs','EndCommandUs','CommandLevels','ThrustGrams'});
        usable=numel(unique(thrust(thrust>tolerance)))>=3;
        coarse=height(positivePlateaus)>=2;
        reason="Powered response has usable measured levels.";
        if coarse, reason="Repeated powered-thrust plateaus: measured data is too coarse for this command grid."; end
        if ~usable, reason="Fewer than three distinct positive thrust readings; powered response is unresolved."; end
        result=struct('Reason',reason,'Passed',usable && ~coarse,'UsablePoweredResponse',usable, ...
            'RepeatedPositivePlateaus',coarse,'PositivePlateaus',positivePlateaus);
        end
    end
end
