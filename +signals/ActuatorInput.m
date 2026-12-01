classdef ActuatorInput
    methods (Static)
        function baseline = baseline_command(inputLimits)
        baseline = max(inputLimits(:,1),min(0,inputLimits(:,2)));
        end

        function commands = commands_at_fractions(actuatorCfg,fractions)
        validateattributes(fractions,{'numeric'},{'vector','real','finite','>=',0,'<=',1});
        limits = signals.ActuatorInput.configured_input_limits(actuatorCfg);
        baseline = signals.ActuatorInput.baseline_command(limits);
        descending = limits(:,2)==baseline & limits(:,1)<baseline;
        limits(descending,:) = fliplr(limits(descending,:));
        commands = limits(:,1)+diff(limits,1,2)*fractions(:).';
        end

        function endpoints = active_endpoints(actuatorCfg)
        assert(isscalar(actuatorCfg),'SYSID:SingleActuatorRequired', ...
            'Directional command sweeps require one selected actuator.');
        limits = signals.ActuatorInput.configured_input_limits(actuatorCfg);
        baseline = signals.ActuatorInput.baseline_command(limits);
        endpoints = limits(limits~=baseline);
        end

        function commands = command_sweep(actuatorCfg,startCommand,stopCommand,stepFraction)
        validateattributes(stepFraction,{'numeric'},{'scalar','real','finite','>',0,'<=',1});
        inputStep = sign(stopCommand-startCommand)*stepFraction*abs(stopCommand-startCommand);
        levels = [startCommand:inputStep:stopCommand,stopCommand];
        commands = signals.ActuatorInput.cast_actuator_input_values(actuatorCfg,levels);
        commands = unique(commands(:),'stable');
        assert(numel(commands)>1,'SYSID:InsufficientCommandLevels', ...
            'A command sweep requires at least two quantized levels.');
        end

        function inputSpan = calculate_actuator_input_span(actuatorCfg)
        inputSpan = signals.ActuatorInput.upper_limit(actuatorCfg) - ...
            signals.ActuatorInput.lower_limit(actuatorCfg);
        end

        function inputLimits = configured_input_limits(actuatorCfg)
        inputLimits = [ ...
            signals.ActuatorInput.lower_limit(actuatorCfg).', ...
            signals.ActuatorInput.upper_limit(actuatorCfg).'];
        end

        function inputLower = lower_limit(actuatorCfg)
        inputLower = signals.ActuatorInput.channel_numeric_field( ...
            actuatorCfg, ...
            "lowerLimit");
        end

        function inputUpper = upper_limit(actuatorCfg)
        inputUpper = signals.ActuatorInput.channel_numeric_field( ...
            actuatorCfg, ...
            "upperLimit");
        end

        function inputDataType = common_input_data_type(actuatorCfg)
        signals.ActuatorInput.validate_nonempty_actuator_config(actuatorCfg);
        inputDataTypes = strings(1, numel(actuatorCfg));

        for actuatorIndex = 1:numel(actuatorCfg)
            inputDataTypes(actuatorIndex) = ...
                signals.InputDataType.canonical_input_data_type( ...
                actuatorCfg(actuatorIndex).dataType);
        end

        inputDataType = inputDataTypes(1);
        if all(inputDataTypes == inputDataType)
            return
        end

        error("SYSID:MixedActuatorWireDataTypes", ...
            "All MIMO actuator channels must use the same firmware command data type.");
        end

        function inputValues = cast_actuator_input_values(actuatorCfg, inputValues)
        inputDataType = signals.ActuatorInput.common_input_data_type(actuatorCfg);

        if any(~isfinite(inputValues(:)))
            error("SYSID:InvalidInputValue", ...
                "Input values must be finite before casting to the firmware command data type.");
        end

        switch inputDataType
            case "uint8"
                inputValues = signals.ActuatorInput.cast_integer_input_values( ...
                    inputValues, 0, 255, "uint8");
            case "uint16"
                inputValues = signals.ActuatorInput.cast_integer_input_values( ...
                    inputValues, 0, 65535, "uint16");
            case "uint32"
                inputValues = signals.ActuatorInput.cast_integer_input_values( ...
                    inputValues, 0, 4294967295, "uint32");
            case "int8"
                inputValues = signals.ActuatorInput.cast_integer_input_values( ...
                    inputValues, ...
                    -128, ...
                    127, ...
                    "int8");
            case "int16"
                inputValues = signals.ActuatorInput.cast_integer_input_values( ...
                    inputValues, ...
                    -32768, ...
                    32767, ...
                    "int16");
            case "int32"
                inputValues = signals.ActuatorInput.cast_integer_input_values( ...
                    inputValues, ...
                    -2147483648, ...
                    2147483647, ...
                    "int32");
            case "single"
                inputValues = cast(single(inputValues), "double");
        end

        signals.ActuatorInput.enforce_configured_input_range(actuatorCfg, inputValues);
        end
    end

    methods (Static, Access = private)
        function validate_nonempty_actuator_config(actuatorCfg)
        if isstruct(actuatorCfg) && ~isempty(actuatorCfg)
            return
        end

        error("SYSID:InvalidActuatorConfig", ...
            "Actuator config must be a nonempty struct or struct array.");
        end

        function values = channel_numeric_field(actuatorCfg, fieldName)
        signals.ActuatorInput.validate_nonempty_actuator_config(actuatorCfg);
        values = zeros(1, numel(actuatorCfg));

        for actuatorIndex = 1:numel(actuatorCfg)
            if ~signals.ActuatorInput.struct_has_member( ...
                    actuatorCfg(actuatorIndex), ...
                    fieldName)
                error("SYSID:MissingActuatorChannelField", ...
                    "Actuator channel %.0f must define %s.", ...
                    actuatorIndex, ...
                    fieldName);
            end

            value = actuatorCfg(actuatorIndex).(char(fieldName));
            if isnumeric(value) && isscalar(value) && isfinite(value)
                values(actuatorIndex) = value;
                continue
            end

            error("SYSID:InvalidActuatorChannelField", ...
                "Actuator channel %.0f field %s must be a finite numeric scalar.", ...
                actuatorIndex, ...
                fieldName);
        end

        if isscalar(values)
            values = values(1);
        end
        end

        function enforce_configured_input_range(actuatorCfg, inputValues)
        lowerLimit = signals.ActuatorInput.lower_limit(actuatorCfg);
        upperLimit = signals.ActuatorInput.upper_limit(actuatorCfg);
        numericInputValues = double(inputValues);

        if isempty(numericInputValues)
            return
        end

        if isscalar(actuatorCfg)
            signals.ActuatorInput.enforce_scalar_configured_input_range( ...
                numericInputValues, ...
                lowerLimit, ...
                upperLimit);
            return
        end

        if ~ismatrix(numericInputValues) || ...
                size(numericInputValues, 2) ~= numel(actuatorCfg)
            error("SYSID:InvalidMimoInputShape", ...
                "MIMO input commands must be an N-by-%.0f matrix.", ...
                numel(actuatorCfg));
        end

        lowerLimit = lowerLimit(:).';
        upperLimit = upperLimit(:).';
        belowLimit = numericInputValues < lowerLimit;
        aboveLimit = numericInputValues > upperLimit;
        if ~any(belowLimit(:)) && ~any(aboveLimit(:))
            return
        end

        [~, failingColumn] = max(any(belowLimit | aboveLimit, 1));
        error("SYSID:InputValueOutsideConfiguredRange", ...
            "Input channel %.0f values %.2f -> %.2f exceed configured actuator limits %.2f -> %.2f.", ...
            failingColumn, ...
            min(numericInputValues(:, failingColumn)), ...
            max(numericInputValues(:, failingColumn)), ...
            lowerLimit(failingColumn), ...
            upperLimit(failingColumn));
        end

        function enforce_scalar_configured_input_range( ...
                numericInputValues, lowerLimit, upperLimit)
        numericInputValues = numericInputValues(:);

        if all(numericInputValues >= lowerLimit) && ...
                all(numericInputValues <= upperLimit)
            return
        end

        error("SYSID:InputValueOutsideConfiguredRange", ...
            "Input values %.2f -> %.2f exceed configured actuator limits %.2f -> %.2f.", ...
            min(numericInputValues), ...
            max(numericInputValues), ...
            lowerLimit, ...
            upperLimit);
        end

        function inputValues = cast_integer_input_values( ...
            inputValues, lowerLimit, upperLimit, inputDataType)
        inputValues = round(inputValues);
        numericInputValues = inputValues(:);

        if any(numericInputValues < lowerLimit) || any(numericInputValues > upperLimit)
            error("SYSID:InputValueOutsideWireType", ...
                "Input values %.2f -> %.2f cannot be represented as %s.", ...
                min(numericInputValues), ...
                max(numericInputValues), ...
                inputDataType);
        end

        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end
    end
end
