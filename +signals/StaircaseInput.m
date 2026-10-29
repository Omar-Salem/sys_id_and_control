classdef StaircaseInput
    methods (Static)
        function [input,levels,starts,ends] = build(actuators,levels,counts)
        levels=signals.ActuatorInput.cast_actuator_input_values(actuators,levels(:));
        validateattributes(counts,{'numeric'},{'vector','integer','positive','finite'});
        if isscalar(counts), counts=repmat(counts,numel(levels),1); end
        assert(numel(counts)==numel(levels),'StaircaseInput:HoldCounts', ...
            'Supply one hold count per command level.');
        counts=counts(:);
        ends=cumsum(counts);
        starts=ends-counts+1;
        input=signals.ActuatorInput.cast_actuator_input_values(actuators,repelem(levels,counts));
        end

        function [levels,starts,ends] = observed(input,minimumSamples)
        validateattributes(input,{'numeric'},{'vector','nonempty','finite'});
        starts=[1;find(diff(double(input(:)))~=0)+1];
        ends=[starts(2:end)-1;numel(input)];
        keep=ends-starts+1>=minimumSamples;
        starts=starts(keep); ends=ends(keep);
        levels=double(input(starts)); levels=levels(:);
        end
    end
end
