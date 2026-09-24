classdef MeasurementFilterCodeGenerator
    properties (Access = private)
        Writers
    end

    properties (Constant, Access = private)
        GeneratedFolderName = "generated_measurement_filter"
    end

    methods
        function obj = MeasurementFilterCodeGenerator(writers)
        arguments
            writers = {measurement_filtering.codegen.StaticSosFilterCodeWriter()}
        end
        obj.Writers = writers;
        end

        function clear_generated_filter(obj, firmwareLibraryPath)
        generatedPath = obj.generated_path(firmwareLibraryPath);
        libraryPath = fileparts(fileparts(char(generatedPath)));
        if ~isfolder(libraryPath)
            error("MeasurementFilterCodegen:MissingLibrary", ...
                "Firmware library does not exist: %s", libraryPath);
        end
        if isfolder(generatedPath)
            rmdir(char(generatedPath), "s");
        end
        fprintf("Removed previously generated measurement filter sources from:\n  %s\n", ...
            generatedPath);
        end

        function result = run(obj, firmwareLibraryPath, filterDesign)
        generatedPath = obj.generated_path(firmwareLibraryPath);
        writer = obj.select_writer(filterDesign);
        obj.prepare_empty_folder(generatedPath);
        writer.write(generatedPath, filterDesign);
        fprintf("Generated measurement filter C++ sources in:\n  %s\n", ...
            generatedPath);
        result = struct("Path", generatedPath, "Design", filterDesign);
        end
    end

    methods (Access = private)
        function generatedPath = generated_path(obj, firmwareLibraryPath)
        generatedPath = fullfile( ...
            string(firmwareLibraryPath), "src", obj.GeneratedFolderName);
        end

        function writer = select_writer(obj, filterDesign)
        for writerIndex = 1:numel(obj.Writers)
            candidateWriter = obj.Writers{writerIndex};
            if candidateWriter.supports(filterDesign)
                writer = candidateWriter;
                return
            end
        end
        error("MeasurementFilterCodegen:UnsupportedImplementation", ...
            "No code writer supports implementation kind '%s'.", ...
            filterDesign.ImplementationKind);
        end

        function prepare_empty_folder(~, folderPath)
        libraryPath = fileparts(fileparts(char(folderPath)));
        if ~isfolder(libraryPath)
            error("MeasurementFilterCodegen:MissingLibrary", ...
                "Firmware library does not exist: %s", libraryPath);
        end
        if isfolder(folderPath)
            rmdir(char(folderPath), "s");
        end
        mkdir(char(folderPath));
        end
    end
end
