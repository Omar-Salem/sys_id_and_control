function setup_sys_id_paths()
repoRoot = fileparts(mfilename("fullpath"));
add_measurement_filtering_paths(repoRoot);
add_open_loop_paths(repoRoot);
add_closed_loop_script_paths(repoRoot);
add_firmware_script_paths(repoRoot);
end

function add_measurement_filtering_paths(repoRoot)
filteringRoot = fullfile(repoRoot, "sys_id", "measurement_filtering");
add_path_if_folder(filteringRoot);
add_path_if_folder(fullfile(filteringRoot, "strategies"));
add_path_if_folder(fullfile(filteringRoot, "codegen"));
end

function add_open_loop_paths(repoRoot)
openLoopRoot = fullfile(repoRoot, "sys_id", "open_loop");
add_path_if_folder(openLoopRoot);
add_path_if_folder(fullfile(openLoopRoot, "identification"));
add_path_if_folder(fullfile(openLoopRoot, "validation"));
add_plant_paths(fullfile(openLoopRoot, "plants"));
end

function add_closed_loop_script_paths(repoRoot)
closedLoopPlantsRoot = fullfile(repoRoot, "sys_id", "closed_loop", "plants");
plantFolders = visible_child_folders(closedLoopPlantsRoot);

for plantIndex = 1:numel(plantFolders)
    add_path_if_folder(fullfile(plantFolders(plantIndex), "scripts"));
end
end

function add_firmware_script_paths(repoRoot)
firmwarePlantsRoot = fullfile(repoRoot, "firmware", "plants");
plantFolders = visible_child_folders(firmwarePlantsRoot);

for plantIndex = 1:numel(plantFolders)
    applicationFolders = visible_child_folders(plantFolders(plantIndex));
    for applicationIndex = 1:numel(applicationFolders)
        add_path_if_folder(fullfile(applicationFolders(applicationIndex), "scripts"));
    end
end
end

function add_plant_paths(plantsRoot)
plantFolders = visible_child_folders(plantsRoot);

for plantIndex = 1:numel(plantFolders)
    plantFolder = plantFolders(plantIndex);
    add_path_if_folder(plantFolder);
    add_path_if_folder(fullfile(plantFolder, "classes"));
    add_path_if_folder(fullfile(plantFolder, "scripts"));
end
end

function folders = visible_child_folders(parentFolder)
folders = strings(0, 1);

if ~isfolder(parentFolder)
    return
end

entries = dir(parentFolder);
for entryIndex = 1:numel(entries)
    entry = entries(entryIndex);
    if ~entry.isdir || startsWith(string(entry.name), ".")
        continue
    end

    folders(end + 1, 1) = string(fullfile(parentFolder, entry.name)); %#ok<AGROW>
end
end

function add_path_if_folder(folderPath)
if isfolder(folderPath)
    addpath(char(folderPath));
end
end
