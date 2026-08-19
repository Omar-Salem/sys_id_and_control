classdef ProjectConfig
    methods (Static)
        function cfg = build_cfg(configPath)
        arguments
            configPath
        end

        cfg = core.ProjectConfig.load_project_config(configPath);
        cfg = core.ProjectConfig.resolve_config_relative_paths(cfg, configPath);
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

        function cfg = resolve_config_relative_paths(cfg, configPath)
        if ~core.ProjectConfig.struct_has_member(cfg, "closedLoopMCUProject")
            return
        end

        closedLoopProject = cfg.closedLoopMCUProject;
        if ~core.ProjectConfig.struct_has_member(closedLoopProject, "path")
            return
        end

        projectPath = strtrim(string(closedLoopProject.path));
        if strlength(projectPath) == 0 || ...
                core.ProjectConfig.is_absolute_path(projectPath)
            return
        end

        configFolder = fileparts(char(configPath));
        cfg.closedLoopMCUProject.path = fullfile(configFolder, projectPath);
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end

        function tf = is_absolute_path(pathValue)
        pathText = char(pathValue);
        if ispc
            tf = startsWith(pathText, "\\") || ...
                ~isempty(regexp(pathText, "^[A-Za-z]:[\\/]", "once"));
            return
        end

        tf = startsWith(pathText, filesep);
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
