clc;
close all;

openLoopRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
addpath(openLoopRoot);

inputPolicy = plants.dc_motor.DcMotorSystemDynamicsInputPolicy();
analysis = SystemDynamicsAnalysis(inputPolicy);
result = analysis.run();
