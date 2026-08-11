classdef ProjectConfig
    methods (Static)
        function cfg = build_cfg(configPath)
        arguments
            configPath
        end

        projectConfig = core.ProjectConfig.load_project_config(configPath);
        cfg = struct();
        cfg.mcu = projectConfig.mcu;
        cfg.actuator = projectConfig.actuator;
        cfg.output = projectConfig.output;
        cfg.repeatability = projectConfig.repeatability;
        cfg.closedLoopMCUProject = projectConfig.closedLoopMCUProject;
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
    end
end
