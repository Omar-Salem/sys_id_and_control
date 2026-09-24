classdef ProjectConfig
    methods (Static)
        function cfg = build_cfg(configPath)
        arguments
            configPath
        end

        [cfg, configPath] = config.ConfigLoader.load(configPath);
        cfg = config.ChannelConfig.normalize(cfg);
        cfg = config.ActuatorLimits.resolve(cfg);
        cfg = config.ProjectConfig.resolve_config_relative_paths(cfg, configPath);
        cfg = config.ProjectConfig.normalize_numeric_values(cfg);
        end
    end

    methods (Static, Access = private)
        function cfg = resolve_config_relative_paths(cfg, configPath)
        projectMember = "closedLoopMCUProject";
        if ~config.ProjectConfig.struct_has_member(cfg, projectMember)
            return
        end

        projectConfig = cfg.(char(projectMember));
        if ~config.ProjectConfig.struct_has_member(projectConfig, "path")
            error("SYSID:MissingClosedLoopMCUProjectPath", ...
                "closedLoopMCUProject.path is required when closedLoopMCUProject is configured.");
        end

        projectPath = strtrim(string(projectConfig.path));
        if strlength(projectPath) == 0 || config.ConfigLoader.is_absolute_path(projectPath)
            return
        end

        configFolder = fileparts(char(configPath));
        cfg.(char(projectMember)).path = char( ...
            config.ConfigLoader.normalize_path_segments( ...
            fullfile(configFolder, char(projectPath))));
        end

        function value = normalize_numeric_values(value)
        if isstruct(value)
            names = fieldnames(value);
            for valueIndex = 1:numel(value)
                for nameIndex = 1:numel(names)
                    name = names{nameIndex};
                    value(valueIndex).(name) = ...
                        config.ProjectConfig.normalize_numeric_values( ...
                        value(valueIndex).(name));
                end
            end
            return
        end

        if iscell(value)
            for valueIndex = 1:numel(value)
                value{valueIndex} = config.ProjectConfig.normalize_numeric_values( ...
                    value{valueIndex});
            end
            return
        end

        if isnumeric(value)
            value = cast(value, "double");
        end
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end
    end
end
