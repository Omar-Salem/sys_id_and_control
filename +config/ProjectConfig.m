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
        configFolder = fileparts(char(configPath));
        pathMembers = ["closedLoopMCUProject", "commonMCULibrary"];
        for memberIndex = 1:numel(pathMembers)
            member = pathMembers(memberIndex);
            if ~config.ProjectConfig.struct_has_member(cfg, member)
                continue
            end

            memberConfig = cfg.(char(member));
            if ~config.ProjectConfig.struct_has_member(memberConfig, "path")
                error("SYSID:MissingConfiguredPath", ...
                    "%s.path is required when %s is configured.", member, member);
            end

            memberPath = strtrim(string(memberConfig.path));
            if strlength(memberPath) == 0 || ...
                    config.ConfigLoader.is_absolute_path(memberPath)
                continue
            end

            cfg.(char(member)).path = char( ...
                config.ConfigLoader.normalize_path_segments( ...
                fullfile(configFolder, char(memberPath))));
        end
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
