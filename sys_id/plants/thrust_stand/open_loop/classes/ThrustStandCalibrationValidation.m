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
        % Report observed powered plateaus, including terminal saturation.
        % Equal readings do not identify the ESC's internal command quantum.
        plateau=thrust(starts)>tolerance & count>=2;
        positivePlateaus=table(commands(starts(plateau)),commands(ends(plateau)), ...
            count(plateau),thrust(starts(plateau)), ...
            'VariableNames',{'StartCommandUs','EndCommandUs','CommandLevels','ThrustGrams'});
        powered=sort(thrust(thrust>tolerance));
        resolvedLevels=zeros(0,1);
        for value=powered'
            if isempty(resolvedLevels) || value-resolvedLevels(end)>tolerance
                resolvedLevels(end+1,1)=value; %#ok<AGROW>
            end
        end
        usable=numel(resolvedLevels)>=3;
        reason="Powered response has usable measured levels.";
        if ~usable, reason="Fewer than three positive thrust levels separated by more than the scale resolution; powered response is unresolved."; end
        result=struct('Reason',reason,'Passed',usable,'UsablePoweredResponse',usable, ...
            'PositivePlateaus',positivePlateaus,'ResolvedPoweredThrustGrams',resolvedLevels, ...
            'CommandSpacingUs',diff(commands),'MeasurementResolutionGrams',options.MeasurementResolutionGrams, ...
            'Interpretation',"Observed plateaus may reflect the ESC response, scale resolution or measurement variability. " + ...
                "Calibration command spacing does not identify an ESC command quantum or guarantee a thrust increase at intermediate commands.");
        end
    end
end
