function tests = test_nonlinear_eom
% Hardware-free checks of the fitted command characteristic and coordinates.
tests = functiontests(localfunctions);
end

function testHangingMotorOffEquilibrium(testCase)
[dx, y] = evaluate([0; 0; 0], 1000);
verifyEqual(testCase, dx, zeros(3, 1));
verifyEqual(testCase, y, 0);
end

function testEstimatedDeadband(testCase)
[dx, ~] = evaluate([0; 0; 0], 1010);
verifyEqual(testCase, dx, zeros(3, 1));
end

function testQuadraticActuatorAndLag(testCase)
% v = (1100-1000)/200 - .1 = .4; target = 2*.4 + 3*.4^2.
[dx, ~] = evaluate([0; 0; .5], 1100);
verifyEqual(testCase, dx, [0; .5; (1.28 - .5)/.2], 'AbsTol', 1e-12);
end

function testNonlinearGravityAndDamping(testCase)
[dx, y] = evaluate([pi/3; 2; 0], 1000);
verifyEqual(testCase, y, pi/3);
verifyEqual(testCase, dx, [2; -20*sin(pi/3)-2; 0], 'AbsTol', 1e-12);
end

function [dx, y] = evaluate(state, command)
normalization = struct('MotorOffCommandUs', 1000, 'CommandSpanUs', 200,'FrictionSpeedScale',.02,'NormalizedDeadband',.1,'Direction',1);
[dx, y] = aeropendulum_equilibrium_eom(0, state, command, ...
    20, 1, 0, .1, .15, .2, 0, 0, {normalization});
end
