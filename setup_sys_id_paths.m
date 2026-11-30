function setup_sys_id_paths()
repoRoot = fileparts(mfilename("fullpath"));
addpath(repoRoot);
add_open_loop_paths(repoRoot);
add_control_paths(repoRoot);
end

function add_open_loop_paths(repoRoot)
openLoopRoot = fullfile(repoRoot, "sys_id", "open_loop");
add_path_if_folder(openLoopRoot);
add_path_if_folder(fullfile(openLoopRoot, "deadzone"));
add_path_if_folder(fullfile(openLoopRoot, "identification"));
add_path_if_folder(fullfile(openLoopRoot, "system_dynamics"));
add_path_if_folder(fullfile(openLoopRoot, "validation"));
for folder = ["functions", "sanity", "noise", "repeatability", "output_range"]
    add_path_if_folder(fullfile(openLoopRoot, "validation", folder));
end
add_plant_paths(fullfile(repoRoot, "sys_id", "plants"));
end

function add_control_paths(repoRoot)
add_path_if_folder(fullfile(repoRoot, "control"));
controlPlantsRoot = fullfile(repoRoot, "control", "plants");
plantFolders = visible_child_folders(controlPlantsRoot);

for plantIndex = 1:numel(plantFolders)
    add_path_if_folder(fullfile(plantFolders(plantIndex), "scripts"));
end
end

function add_plant_paths(plantsRoot)
plantFolders = visible_child_folders(plantsRoot);

for plantIndex = 1:numel(plantFolders)
    plantFolder = plantFolders(plantIndex);
    add_path_if_folder(plantFolder);
    add_path_if_folder(fullfile(plantFolder, "classes"));
    add_path_if_folder(fullfile(plantFolder, "scripts"));

    methodNames = ["open_loop", "closed_loop"];
    for methodIndex = 1:numel(methodNames)
        methodFolder = fullfile(plantFolder, methodNames(methodIndex));
        add_path_if_folder(methodFolder);
        add_path_if_folder(fullfile(methodFolder, "classes"));
        add_path_if_folder(fullfile(methodFolder, "functions"));
        add_path_if_folder(fullfile(methodFolder, "scripts"));
    end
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
