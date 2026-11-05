projectRoot=fileparts(mfilename('fullpath'));
for level=1:5, projectRoot=fileparts(projectRoot); end
cd(projectRoot); addpath(projectRoot); setup_sys_id_paths;
set(groot,'DefaultFigureVisible','off');
s=load('sys_id/plants/aeropendulum/data/aeropendulum_open_loop.mat');
c=load('sys_id/plants/aeropendulum/data/aeropendulum_candidate_checkpoint.mat');
out='sys_id/plants/aeropendulum/data/latest_model_diagnostics'; if ~isfolder(out), mkdir(out); end
fprintf('SOURCE %s\n',s.modelFit.BestCandidateName); disp(s.modelFit.TestMetrics);
for k=1:numel(c.outcomes)
 o=c.outcomes{k}; fprintf('CANDIDATE %d: %s; %.1f s\n',k,o.State,o.FitSeconds); disp(o.Failure);
end
base=s.identification.Profile.MotorOffBaselineSampleCount;
prep=s.identification.Profile.PoweredPreparationSampleCount;
sets={s.identification.Training,s.identification.Validation,s.identification.Test};
names=["Training","Validation","Test"]; phases=["Baseline","Preparation","Excitation"];
metrics=table; commands=table; options=compareOptions('InitialCondition','z');
figure('Position',[100 100 1200 850]); tl=tiledlayout(3,2);
for split=1:3
 data=sets{split};
 for k=1:numel(data.ExperimentName)
  d=getexp(data,k); y=d.OutputData; u=d.InputData;
  free=compare(d,s.best_model,Inf,options); one=compare(d,s.best_model,1,options);
  yh=free.OutputData; yp=one.OutputData; e=y-yh;
  regions={1:base,base+(1:prep),base+prep+1:numel(y)};
  for phase=1:3
   idx=regions{phase}; err=e(idx); v=y(idx); scale=norm(v-mean(v));
   fit=100*(1-norm(err)/max(eps,scale));
   metrics=[metrics;table(names(split),k,phases(phase),numel(idx),rad2deg(sqrt(mean(err.^2))), ...
    rad2deg(mean(err)),100*sum(err.^2)/max(eps,sum(e.^2)),fit, ...
    rad2deg(sqrt(mean((v-yp(idx)).^2))), ...
    'VariableNames',{'Dataset','Run','Phase','Samples','SimulationRmseDegrees','BiasDegrees','ErrorEnergyPercent','SimulationFitPercent','OneStepRmseDegrees'})];
  end
  idx=regions{3};
  for command=unique(u(idx))'
   mask=idx(u(idx)==command);
   commands=[commands;table(names(split),k,command+s.identification.Coordinates.InputOffsetUs,numel(mask), ...
    rad2deg(mean(e(mask))),rad2deg(sqrt(mean(e(mask).^2))), ...
    'VariableNames',{'Dataset','Run','CommandUs','Samples','BiasDegrees','RmseDegrees'})];
  end
  if k==1
   t=(0:numel(y)-1)*d.Ts;
   nexttile(2*split-1); plot(t,rad2deg([y yh yp])); xline(base*d.Ts); xline((base+prep)*d.Ts);
   title(names(split)+' run 1'); ylabel('Angle relative to hanging (deg)'); xlabel('Time (s)'); legend('Measured filtered','Free simulation','One-step prediction');
   nexttile(2*split); plot(t,rad2deg(e)); xline(base*d.Ts); xline((base+prep)*d.Ts); ylabel('Measured minus simulation (deg)'); xlabel('Time (s)');
  end
 end
end
exportgraphics(tl,fullfile(out,'responses.png'),'Resolution',140);
writetable(metrics,fullfile(out,'phase_metrics.csv')); writetable(commands,fullfile(out,'command_residuals.csv'));
disp(metrics);
summary=groupsummary(metrics,{'Dataset','Phase'},'mean',{'SimulationRmseDegrees','BiasDegrees','ErrorEnergyPercent','OneStepRmseDegrees'}); disp(summary);
writetable(summary,fullfile(out,'phase_summary.csv'));
save(fullfile(out,'diagnostics.mat'),'metrics','commands','summary');
