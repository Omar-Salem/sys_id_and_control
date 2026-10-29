classdef ReferenceGovernor
    methods (Static)
        function [angle,rate,acceleration] = step(angle,rate,target,sampleTime,maximumRate,maximumAcceleration)
        % Brake early enough to keep rate and acceleration bounded at the target.
        oldRate=rate;
        distance=target-angle;
        step=maximumAcceleration*sampleTime;
        direction=sign(distance);
        brakingSpeed=max(0,sqrt(max(0,(step/2)^2+ ...
            2*maximumAcceleration*abs(distance)-step*direction*oldRate))-step/2);
        goal=direction*min(maximumRate,brakingSpeed);
        rate=oldRate+max(-step,min(step,goal-oldRate));
        next=angle+(oldRate+rate)*sampleTime/2;
        if distance*(target-next)<=0 && abs(oldRate)<=step
            next=target; rate=0;
        end
        angle=next;
        acceleration=(rate-oldRate)/sampleTime;
        end

    end
end
