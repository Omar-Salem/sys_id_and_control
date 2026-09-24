classdef ConfigLoader
    methods (Static)
        function [projectConfig, configPath] = load(configPath)
        configPath = config.ConfigLoader.canonical_config_path(configPath);
        projectConfig = config.ConfigLoader.load_with_stack( ...
            configPath, strings(0, 1));
        end

        function normalizedPath = normalize_path_segments(pathValue)
        pathSeparator = string(filesep);
        pathText = string(pathValue);
        if ispc
            pathText = replace(pathText, "/", pathSeparator);
        else
            pathText = replace(pathText, "\", pathSeparator);
        end

        segments = split(pathText, pathSeparator);
        normalizedSegments = strings(numel(segments), 1);
        normalizedSegmentCount = 0;
        for segmentIndex = 1:numel(segments)
            segment = segments(segmentIndex);
            if strlength(segment) == 0 || segment == "."
                continue
            end
            if segment == ".."
                if normalizedSegmentCount > 0
                    normalizedSegmentCount = normalizedSegmentCount - 1;
                end
                continue
            end
            normalizedSegmentCount = normalizedSegmentCount + 1;
            normalizedSegments(normalizedSegmentCount) = segment;
        end

        if normalizedSegmentCount == 0
            if startsWith(pathText, pathSeparator)
                normalizedPath = pathSeparator;
                return
            end
            normalizedPath = ".";
            return
        end

        normalizedSegments = normalizedSegments(1:normalizedSegmentCount);
        joinedPath = strjoin(normalizedSegments, pathSeparator);
        if startsWith(pathText, pathSeparator)
            normalizedPath = pathSeparator + joinedPath;
            return
        end
        normalizedPath = joinedPath;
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
    end

    methods (Static, Access = private)
        function projectConfig = load_with_stack(configPath, configStack)
        configPath = config.ConfigLoader.canonical_config_path(configPath);
        if ~isfile(configPath)
            error("SYSID:MissingConfigFile", ...
                "SysID config file not found: %s.", configPath);
        end
        if any(configStack == configPath)
            error("SYSID:RecursiveConfigExtends", ...
                "SysID config extends cycle includes: %s.", configPath);
        end

        rawConfig = jsondecode(fileread(configPath));
        if ~config.ConfigLoader.struct_has_member(rawConfig, "extends")
            projectConfig = rawConfig;
            return
        end

        baseConfigPath = config.ConfigLoader.resolve_extends_path( ...
            configPath, rawConfig.extends);
        overlayConfig = rmfield(rawConfig, "extends");
        baseConfig = config.ConfigLoader.load_with_stack( ...
            baseConfigPath, [configStack; configPath]);
        projectConfig = config.ConfigMerger.merge(baseConfig, overlayConfig);
        end

        function configPath = canonical_config_path(configPath)
        configPath = string(configPath);
        if ~config.ConfigLoader.is_absolute_path(configPath)
            configPath = string(fullfile(pwd, char(configPath)));
        end
        configPath = config.ConfigLoader.normalize_path_segments(configPath);
        end

        function extendsPath = resolve_extends_path(configPath, rawExtendsPath)
        extendsPath = strtrim(string(rawExtendsPath));
        if strlength(extendsPath) == 0
            error("SYSID:InvalidConfigExtends", ...
                "SysID config extends path must be nonempty.");
        end
        if ~config.ConfigLoader.is_absolute_path(extendsPath)
            configFolder = fileparts(char(configPath));
            extendsPath = string(fullfile(configFolder, char(extendsPath)));
        end
        extendsPath = config.ConfigLoader.canonical_config_path(extendsPath);
        end

        function tf = struct_has_member(value, fieldName)
        tf = isstruct(value) && any(strcmp(fieldnames(value), char(fieldName)));
        end
    end
end
