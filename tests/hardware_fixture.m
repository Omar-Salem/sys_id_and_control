function path = hardware_fixture(source)
% Resolve immutable real experiment snapshots; never use a latest-run substitute.
root = fileparts(fileparts(mfilename('fullpath')));
relative = string(source);
prefix = string(root)+filesep;
if startsWith(relative,prefix)
    relative = extractAfter(relative,strlength(prefix));
end
relative = replace(relative,filesep,'/');
folder = fullfile(root,'tests','fixtures','hardware');
manifestPath = fullfile(folder,'manifest.json');
assert(isfile(manifestPath),'Tests:MissingCaptureManifest','Recorded hardware fixture manifest is required.');
manifest = jsondecode(fileread(manifestPath));
index = find(string({manifest.Path})==relative,1);
assert(~isempty(index),'Tests:MissingHardwareCapture', ...
    'Required real hardware snapshot is missing: %s. Record and review the experiment; do not substitute the latest run or synthetic data.',relative);
path = fullfile(folder,relative);
assert(isfile(path),'Tests:MissingHardwareCapture','Required recorded hardware snapshot is missing: %s',path);
file = fopen(path,'rb'); cleanup = onCleanup(@() fclose(file));
bytes = fread(file,Inf,'*uint8');
digest = java.security.MessageDigest.getInstance('SHA-256'); digest.update(bytes);
actual = reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]);
assert(strcmpi(actual,manifest(index).Sha256),'Tests:ChangedHardwareCapture', ...
    'Hardware fixture changed without a reviewed manifest update: %s',path);
end
