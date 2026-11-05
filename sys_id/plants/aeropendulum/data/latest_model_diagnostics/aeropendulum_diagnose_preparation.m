projectRoot=fileparts(mfilename('fullpath'));
for level=1:5, projectRoot=fileparts(projectRoot); end
cd(projectRoot); addpath(projectRoot); setup_sys_id_paths;
s=load('sys_id/plants/aeropendulum/data/aeropendulum_open_loop.mat');
out='sys_id/plants/aeropendulum/data/latest_model_diagnostics';
base=s.identification.Profile.MotorOffBaselineSampleCount; prep=s.identification.Profile.PoweredPreparationSampleCount;
sets={s.identification.Training,s.identification.Validation,s.identification.Test}; names=["Training","Validation","Test"];
startup=table; tails=table;
for split=1:3
 for k=1:numel(sets{split}.ExperimentName)
  d=getexp(sets{split},k); y=d.OutputData;u=d.InputData; dt=d.Ts;
  initial=median(y(1:base)); idx=base+prep-round(1/dt)+1:base+prep;
  startup=[startup;table(names(split),k,u(base+1)+s.identification.Coordinates.InputOffsetUs, ...
   rad2deg(mean(y(idx)-initial)),rad2deg(range(y(base+1:base+prep))), ...
   'VariableNames',{'Dataset','Run','PreparationCommandUs','FinalPreparationShiftDegrees','PreparationSpanDegrees'})];
  idx=numel(y)-round(2/dt)+1:numel(y);
  tails=[tails;table(names(split),k,min(u(idx))+1000,max(u(idx))+1000,rad2deg(mean(y(idx))),rad2deg(std(y(idx))), ...
   'VariableNames',{'Dataset','Run','FinalCommandMinimumUs','FinalCommandMaximumUs','FinalAngleDegrees','FinalAngleStdDegrees'})];
 end
end
writetable(startup,fullfile(out,'preparation_response.csv'));writetable(tails,fullfile(out,'final_response.csv')); disp(startup);disp(tails);
for command=[1090 1095 1100 1105]
 disp(s.equilibriumMap.Holds(s.equilibriumMap.Holds.CommandUs==command,:));
end
