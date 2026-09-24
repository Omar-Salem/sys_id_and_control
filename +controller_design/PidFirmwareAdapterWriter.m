classdef PidFirmwareAdapterWriter
    methods
        function write(obj, codegenPath, modelName)
        obj.write_text_file( ...
            fullfile(codegenPath, "pid_controller_generated_api.h"), ...
            obj.header_lines());
        obj.write_text_file( ...
            fullfile(codegenPath, "pid_controller_generated_api.c"), ...
            obj.source_lines(modelName));
        end
    end

    methods (Access = private)
        function write_text_file(~, filePath, lines)
        fileId = fopen(char(filePath), "w");
        if fileId < 0
            error("ControllerCodegen:CannotWriteAdapter", ...
                "Could not write generated firmware adapter: %s.", ...
                char(filePath));
        end
        cleanup = onCleanup(@() fclose(fileId));
        for lineIndex = 1:numel(lines)
            fprintf(fileId, "%s\n", char(lines(lineIndex)));
        end
        end

        function lines = header_lines(~)
        lines = [
            "#pragma once"
            ""
            "#ifdef __cplusplus"
            "extern ""C"" {"
            "#endif"
            ""
            "void pid_controller_generated_reset(void);"
            "float pid_controller_generated_update("
            "  float reference,"
            "  float velocity,"
            "  float outMin,"
            "  float outMax);"
            ""
            "#ifdef __cplusplus"
            "}"
            "#endif"
            ];
        end

        function lines = source_lines(~, modelName)
        lines = [
            "#include ""pid_controller_generated_api.h"""
            "#include """ + modelName + ".h"""
            ""
            "void pid_controller_generated_reset(void)"
            "{"
            "  " + modelName + "_initialize();"
            "}"
            ""
            "float pid_controller_generated_update("
            "  float reference,"
            "  float velocity,"
            "  float outMin,"
            "  float outMax)"
            "{"
            "  " + modelName + "_U.reference = reference;"
            "  " + modelName + "_U.velocity = velocity;"
            "  " + modelName + "_U.outMin = outMin;"
            "  " + modelName + "_U.outMax = outMax;"
            ""
            "  " + modelName + "_step();"
            ""
            "  return " + modelName + "_Y.command;"
            "}"
            ];
        end
    end
end
