function work = maximum_aeropendulum_step_work(map, baseline, upper, torqueAngleFactor)
work = NaN;
if baseline < map.breaks(1) || upper > map.breaks(end) || upper < baseline
    return
end
commands = [baseline, upper, map.breaks(map.breaks >= baseline & map.breaks <= upper)];
for index = 1:map.pieces
    left = max(baseline, map.breaks(index));
    right = min(upper, map.breaks(index + 1));
    if right <= left
        continue
    end
    extrema = roots(polyder(map.coefs(index, :)));
    extrema = real(extrema(abs(imag(extrema)) < 1e-10)) + map.breaks(index);
    commands = [commands, extrema(extrema > left & extrema < right).']; %#ok<AGROW>
end
thrustChange = ppval(map, commands) - ppval(map, baseline);
work = torqueAngleFactor * max(abs(thrustChange));
end
