classdef (InferiorClasses = {?iddata}) DelayedNonlinearModel
    % Exact integer-sample input delay around a continuous nonlinear model.
    % Pre-record input is zero (motor off in the normalized identification data).
    properties (SetAccess = private)
        Plant
        DelaySamples
        SampleTimeSeconds
        InputDelay
    end
    methods
        function obj = DelayedNonlinearModel(plant, delaySamples, sampleTimeSeconds)
        validateattributes(delaySamples, {'numeric'}, {'scalar','finite','integer','nonnegative'});
        validateattributes(sampleTimeSeconds, {'numeric'}, {'scalar','finite','positive'});
        obj.Plant = plant;
        obj.DelaySamples = delaySamples;
        obj.SampleTimeSeconds = sampleTimeSeconds;
        obj.InputDelay = delaySamples*sampleTimeSeconds;
        end

        function data = delayed_input(obj, data)
        if isnumeric(data)
            data = obj.shift(data);
            return
        end
        inputs = data.InputData;
        if iscell(inputs)
            for index = 1:numel(inputs)
                experiment = getexp(data,index);
                obj.validate_sample_time(experiment.Ts);
                inputs{index} = obj.shift(inputs{index});
            end
        else
            obj.validate_sample_time(data.Ts);
            inputs = obj.shift(inputs);
        end
        data.InputData = inputs;
        end

        function varargout = compare(data, obj, varargin)
        [varargout{1:nargout}] = compare(obj.delayed_input(data), obj.Plant, varargin{:});
        end

        function varargout = sim(obj, input, varargin)
        [varargout{1:nargout}] = sim(obj.Plant, obj.delayed_input(input), varargin{:});
        end

        function varargout = resid(data, obj, varargin)
        [varargout{1:nargout}] = resid(obj.delayed_input(data), obj.Plant, varargin{:});
        if ~isempty(varargout)
            % Diagnose residual correlation against the original applied command.
            varargout{1}.InputData = data.InputData;
        end
        end

        function count = nparams(obj, varargin)
        % Delay is a searched structural choice, as nk is for NLARX/NLHW.
        count = nparams(obj.Plant, varargin{:});
        end
    end
    methods (Access = private)
        function output = shift(obj, input)
        output = zeros(size(input), 'like', input);
        if obj.DelaySamples < size(input,1)
            output(obj.DelaySamples+1:end,:) = input(1:end-obj.DelaySamples,:);
        end
        end

        function validate_sample_time(obj, value)
        if abs(value-obj.SampleTimeSeconds) > 16*eps(max(value,obj.SampleTimeSeconds))
            error('DelayedModel:SampleTimeMismatch', ...
                'Transport delay requires the identification sample time %.9g s.',obj.SampleTimeSeconds);
        end
        end
    end
    methods (Static)
        function model = fit(data, initialModel, delaySamples, options)
        experiment = getexp(data,1);
        template = model_fitting.non_linear.DelayedNonlinearModel(initialModel, delaySamples, experiment.Ts);
        plant = nlgreyest(template.delayed_input(data), initialModel, options);
        model = model_fitting.non_linear.DelayedNonlinearModel(plant, delaySamples, experiment.Ts);
        end
    end
end
