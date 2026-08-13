classdef ProjectConfig
    methods (Static)
        function cfg = build_cfg(configPath)
        arguments
            configPath
        end

        cfg = core.ProjectConfig.load_project_config(configPath);
        cfg = core.ProjectConfig.normalize_numeric_values(cfg);
        end
    end

    methods (Static, Access = private)
        function projectConfig = load_project_config(configPath)
        configPath = string(configPath);

        if ~isfile(configPath)
            error("SYSID:MissingConfigFile", ...
                "SysID config file not found: %s.", ...
                configPath);
        end

        projectConfig = jsondecode(fileread(configPath));
        end

        function value = normalize_numeric_values(value)
        if isstruct(value)
            names = fieldnames(value);

            for valueIndex = 1:numel(value)
                for nameIndex = 1:numel(names)
                    name = names{nameIndex};
                    value(valueIndex).(name) = ...
                        core.ProjectConfig.normalize_numeric_values( ...
                        value(valueIndex).(name));
                end
            end
            return
        end

        if iscell(value)
            for valueIndex = 1:numel(value)
                value{valueIndex} = core.ProjectConfig.normalize_numeric_values( ...
                    value{valueIndex});
            end
            return
        end

        if isnumeric(value)
            value = cast(value, "double");
        end
        end
    end
end
