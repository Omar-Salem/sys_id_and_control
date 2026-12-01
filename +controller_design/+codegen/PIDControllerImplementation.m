classdef PIDControllerImplementation
    properties (Constant, Access = private)
        AntiWindupMode = "clamping"
        DefaultFilterCoefficient = single(100)
    end

    methods (Static)
        function text = sample_time_text(data)
        % One round-trip single-precision clock contract for model and replay.
        text = num2str(data.sampleTimeSeconds,'%.9g');
        end
    end

    methods
        function controllerData = prepare(obj, pidController, cfg, modelName)
        sampleTimeSeconds = 1 / cfg.mcu.sampleRateHz;
        discreteController = obj.make_discrete_controller( ...
            pidController, sampleTimeSeconds);
        filterCoefficient = obj.calculate_filter_coefficient(discreteController);

        controllerData = struct( ...
            "modelName", modelName, ...
            "proportionalGain", single(discreteController.Kp), ...
            "integralGain", single(discreteController.Ki), ...
            "derivativeGain", single(discreteController.Kd), ...
            "filterCoefficient", single(filterCoefficient), ...
            "sampleTimeSeconds", single(sampleTimeSeconds), ...
            "integratorMethod", obj.pid_formula_to_block_method( ...
                discreteController.IFormula), ...
            "filterMethod", obj.pid_formula_to_block_method( ...
                discreteController.DFormula), ...
            "antiWindupMode", obj.AntiWindupMode, ...
            "discreteController", obj.quantize_controller( ...
                discreteController, filterCoefficient));
        end
    end

    methods (Access = private)
        function implementedController = quantize_controller(~, ...
                discreteController, filterCoefficient)
        implementedController = discreteController;
        implementedController.Kp = double(single(discreteController.Kp));
        implementedController.Ki = double(single(discreteController.Ki));
        implementedController.Kd = double(single(discreteController.Kd));
        if implementedController.Kd ~= 0
            implementedController.Tf = 1 / double(single(filterCoefficient));
        end
        end

        function discreteController = make_discrete_controller( ...
                ~, pidController, sampleTimeSeconds)
        controllerSampleTime = pidController.Ts;
        if controllerSampleTime == 0
            discreteController = c2d(pidController, sampleTimeSeconds, "tustin");
            return
        end
        if controllerSampleTime < 0
            error("ControllerCodegen:InvalidControllerSampleTime", ...
                "Controller sample time must be continuous, fixed discrete, or equal to the MCU sample time.");
        end

        sampleTimeTolerance = max(eps(sampleTimeSeconds), 1e-12);
        if abs(controllerSampleTime - sampleTimeSeconds) <= sampleTimeTolerance
            discreteController = pidController;
            return
        end
        discreteController = d2d(pidController, sampleTimeSeconds, "tustin");
        end

        function filterCoefficient = calculate_filter_coefficient( ...
                obj, discreteController)
        if discreteController.Kd == 0 && discreteController.Tf == 0
            filterCoefficient = obj.DefaultFilterCoefficient;
            return
        end
        if discreteController.Tf <= 0 || ~isfinite(discreteController.Tf)
            error("ControllerCodegen:InvalidDerivativeFilter", ...
                "PIDF derivative filter time constant must be finite and positive.");
        end
        filterCoefficient = 1 / discreteController.Tf;
        end

        function blockMethod = pid_formula_to_block_method(~, pidFormula)
        switch string(pidFormula)
            case "ForwardEuler"
                blockMethod = "Forward Euler";
            case "BackwardEuler"
                blockMethod = "Backward Euler";
            case "Trapezoidal"
                blockMethod = "Trapezoidal";
            otherwise
                error("ControllerCodegen:UnsupportedDiscreteFormula", ...
                    "Unsupported PID discrete formula: %s.", string(pidFormula));
        end
        end
    end
end
