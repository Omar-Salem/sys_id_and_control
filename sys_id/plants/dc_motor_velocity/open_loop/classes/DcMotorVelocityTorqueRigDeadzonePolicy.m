classdef DcMotorVelocityTorqueRigDeadzonePolicy < DcMotorVelocityDeadzonePolicy
    methods
        function profile = discovery_profile(obj, cfg)
        profile = discovery_profile@DcMotorVelocityDeadzonePolicy(obj, cfg);
        profile.ContextName = "TORQUE-RIG STEPPING-STONE";
        profile.ContextPurpose = ...
            "Used only to choose torque-map PWM tiers; not robot-drive deadzone.";
        end

        function handle_result(~, ~, result)
        if result.Summary.IsComplete
            fprintf("Torque-rig deadzone discovery complete.\n");
        else
            fprintf("Torque-rig deadzone discovery incomplete.\n");
        end

        fprintf( ...
            "This torque-rig deadzone is only a stepping stone for choosing torque-map PWM tiers.\n");
        fprintf( ...
            "No robot-drive deadzone parameters were written; measure robot-drive deadzone separately before firmware tuning.\n");
        end
    end
end
