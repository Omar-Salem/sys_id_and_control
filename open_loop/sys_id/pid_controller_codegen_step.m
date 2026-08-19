function output = pid_controller_codegen_step( ...
    reference, velocity, numerator, denominator, outMin, outMax)
%#codegen
errorSignal = reference - velocity;

% Persistent states for 2nd-order Direct Form II Transposed structure.
persistent b_states
if isempty(b_states)
    b_states = zeros(2, 1, "like", errorSignal);
end

% numerator = [b0, b1, b2], denominator = [1, a1, a2]
rawOutput = numerator(1) * errorSignal + b_states(1);

if rawOutput > outMax
    output = outMax;
elseif rawOutput < outMin
    output = outMin;
else
    output = rawOutput;
end

isSaturated = rawOutput ~= output;
sameSign = sign(errorSignal) == sign(rawOutput);

if ~(isSaturated && sameSign)
    b_states(1) = numerator(2) * errorSignal - denominator(2) * output + b_states(2);
    b_states(2) = numerator(3) * errorSignal - denominator(3) * output;
end
end
