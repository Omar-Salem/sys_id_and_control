classdef DeploymentReadinessChecker
    methods (Static)
        function result = run(cfg,implementation,robustness,identification)
        s=cfg.controller; p=implementation.Plant;
        holds=identification.EquilibriumMap.Holds;
        stable=holds.AngleFromHangingDegrees(holds.Stable);
        maximumMeasured=NaN;
        if ~isempty(stable), maximumMeasured=max(stable); end
        coverage=~isempty(stable) && maximumMeasured>=s.maximumAngleDegrees;
        v=p.ActuatorSpanUs/p.CommandSpanUs;
        effective=max(0,v-p.NormalizedDeadband);
        authority=double(v>p.NormalizedDeadband)*(p.OnsetRatio+p.LinearRatio*effective+p.QuadraticRatio*effective^2);
        requiredAuthority=sin(p.MaximumAngle)*(1+s.holdingTorqueReserveFraction);
        holding=authority>=requiredAuthority;
        names=["measured equilibrium coverage";"horizontal holding reserve";"full reference range exercised"];
        passed=[coverage;holding; ...
            min(s.validationAnglesDegrees)<=0 && max(s.validationAnglesDegrees)>=s.maximumAngleDegrees];
        details=[string(sprintf('Stable measured coverage %.2f° (%.4f rad); requested %.2f° (%.4f rad)', ...
                maximumMeasured,deg2rad(maximumMeasured),s.maximumAngleDegrees,p.MaximumAngle)); ...
            string(sprintf('Maximum modeled torque / gravity torque %.4f; required %.4f with %.1f%% reserve', ...
                authority,requiredAuthority,100*s.holdingTorqueReserveFraction)); ...
            "Validation references must cover the entire requested range"];
        checks=table(names,passed,details,'VariableNames',{'Check','Passed','Detail'});
        result=controller_design.NonlinearControllerDeploymentReadinessChecker.run( ...
            implementation,robustness,s,cfg.closedLoopMCUProject.path,p.SampleTimeSeconds,checks);
        end
    end
end
