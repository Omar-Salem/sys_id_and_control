function path = hardware_fixture(source)
% Resolve the latest canonical validation, open-loop or closed-loop hardware capture.
root = fileparts(fileparts(mfilename('fullpath')));
relative = string(source);
prefix = string(root)+filesep;
if startsWith(relative,prefix)
    relative = extractAfter(relative,strlength(prefix));
end
relative = replace(relative,filesep,'/');
if startsWith(relative,"sys_id/plants/")
    names = regexp(char(relative),'^sys_id/plants/(\w+)/data/(\w+)_(validation|open_loop|closed_loop)\.mat$', ...
        'tokens','once');
    assert(~isempty(names) && strcmp(names{1},names{2}), ...
        'Tests:InvalidHardwareCapturePath','Use the canonical plant capture: %s',relative);
    path = fullfile(root,relative);
else
    folder = fullfile(root,'tests','fixtures','hardware');
    manifest = jsondecode(fileread(fullfile(folder,'manifest.json')));
    index = find(string({manifest.Path})==relative,1);
    assert(~isempty(index),'Tests:MissingHardwareCapture','Required auxiliary hardware capture is missing: %s',relative);
    path = fullfile(folder,relative);
    file = fopen(path,'rb');
    assert(file>=0,'Tests:MissingHardwareCapture','Required auxiliary hardware capture is missing: %s',path);
    cleanup = onCleanup(@() fclose(file));
    bytes = fread(file,Inf,'*uint8');
    digest = java.security.MessageDigest.getInstance('SHA-256'); digest.update(bytes);
    actual = reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]);
    assert(strcmpi(actual,manifest(index).Sha256),'Tests:ChangedHardwareCapture', ...
        'Auxiliary fixture changed without review: %s',path);
end
assert(isfile(path),'Tests:MissingHardwareCapture', ...
    'Required latest hardware capture is missing: %s. Run the corresponding hardware workflow.',path);
end
