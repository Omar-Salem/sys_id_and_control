"""One source fingerprint implementation for PlatformIO and the acquisition client."""
import hashlib
import json
import sys
from pathlib import Path

SOURCE_SUFFIXES = {'.h', '.hpp', '.hh', '.c', '.cpp', '.cc', '.cxx', '.s', '.inc', '.ipp', '.py', '.ini', '.json'}


def fingerprint(manifest):
    files = {Path(name) for name in manifest['Files']}
    for name in manifest['Roots']:
        root = Path(name)
        if root.is_dir():
            files.update(path for path in root.rglob('*') if path.is_file()
                         and path.suffix.lower() in SOURCE_SUFFIXES
                         and not {'.pio', '__pycache__'}.intersection(path.relative_to(root).parts))
    digest = hashlib.sha256(manifest['BuildOptionsHash'].encode())
    for path in sorted(files):
        digest.update(str(path).encode())
        digest.update(b'\0')
        digest.update(path.read_bytes())
        digest.update(b'\0')
    # Missing include directories are part of the snapshot too: adding a generated
    # measurement filter must invalidate a build that used the pass-through channel.
    digest.update(json.dumps(manifest['Roots'], sort_keys=True).encode())
    return digest.hexdigest()


def expected(plant):
    firmware = Path(__file__).resolve().parent.parent
    paths = [*firmware.glob('plants/*/.pio/build/*/firmware_identity.json'),
             *firmware.glob('plants/*/*/.pio/build/*/firmware_identity.json')]
    identities = []
    for path in sorted(paths):
        manifest = json.loads(path.read_text())
        if manifest['PlantIdentity'] != plant:
            continue
        if Path(manifest['Project']).resolve() != path.parents[3].resolve():
            raise ValueError('Firmware build belongs to a different checkout. Rebuild and upload from this project.')
        identities.append({'Fingerprint': fingerprint(manifest),
                           'PlantIdentity': plant, 'Environment': manifest['Environment'],
                           'Project': manifest['Project']})
    if not identities:
        raise ValueError(f'No local acquisition firmware build for {plant}. Build and upload its open-loop PlatformIO project first.')
    return identities


def configure(env):
    from project_config import read_project_config
    script = next(Path(name).resolve() for name in env.GetExtraScripts('post')
                  if Path(name).name == 'firmware_identity.py')
    project = Path(env.subst('$PROJECT_DIR')).resolve()
    build = Path(env.subst('$BUILD_DIR')).resolve()
    config = (project / env.GetProjectOption('custom_plant_config_file')).resolve()
    files = {project / 'platformio.ini', script}
    config_path = config
    while True:
        files.add(config_path)
        raw = json.loads(config_path.read_text())
        if 'extends' not in raw:
            break
        config_path = (config_path.parent / raw['extends']).resolve()
    files.update(project.parent.glob('*.py'))
    files.update(project.glob('*.py'))
    for extra_script in env.GetExtraScripts('pre') + env.GetExtraScripts('post'):
        files.add(Path(extra_script).resolve())
    credentials = (project / env.GetProjectOption('custom_wifi_credentials_file')).resolve()
    files.add(credentials)
    objects = env.Flatten(env.get('PIOBUILDFILES', []))
    environments = [env, *[node.get_executor().get_build_env() for node in objects]]
    builders = [builder for builder in env.GetLibBuilders() if builder.is_dependent]
    environments.extend(builder.env for builder in builders)
    roots = {project / 'src', project / 'include', script.parent,
             script.parent.parent / 'plants' / 'shared'}
    for builder in builders:
        roots.update(Path(name).resolve() for name in builder.get_include_dirs())
        library_manifest = Path(builder.path) / 'library.json'
        if library_manifest.exists():
            files.add(library_manifest)
    for node in objects:
        for source in node.sources:
            files.add(Path(source.srcnode().get_abspath()).resolve())
    for scope in environments:
        for name in scope.get('CPPPATH', []):
            path = Path(scope.subst(str(name))).resolve()
            if build not in path.parents and path != build:
                roots.add(path)
        for define in scope.get('CPPDEFINES', []):
            if isinstance(define, tuple) and len(define) == 2:
                path = Path(str(define[1]).replace('\\"', '').strip('"'))
                if path.is_absolute() and path.suffix == '.h':
                    roots.add(path.parent)
    options = {key: str(env.get(key, '')) for key in
               ('CPPDEFINES', 'CCFLAGS', 'CXXFLAGS', 'LINKFLAGS', 'BOARD', 'PIOPLATFORM', 'PIOFRAMEWORK')}
    manifest = {'PlantIdentity': read_project_config(config)['mcu']['plantIdentity'],
                'Environment': env.subst('$PIOENV'), 'Project': str(project),
                'Files': sorted(str(path) for path in files),
                'Roots': sorted(str(path) for path in roots),
                'BuildOptionsHash': hashlib.sha256(json.dumps(options, sort_keys=True).encode()).hexdigest()}
    identity = fingerprint(manifest)
    build.mkdir(parents=True, exist_ok=True)
    header = build / 'FirmwareIdentity.h'
    content = f'#pragma once\nstatic constexpr char firmwareBuildFingerprint[] = "{identity}";\n'
    if not header.exists() or header.read_text() != content:
        header.write_text(content)
    for scope in environments:
        scope.PrependUnique(CPPPATH=[str(build)])
    manifest['Fingerprint'] = identity
    (build / 'firmware_identity.json').write_text(json.dumps(manifest, sort_keys=True))
    print(f'Acquisition firmware fingerprint: {identity}')


if __name__ == '__main__':
    try:
        print(json.dumps(expected(sys.argv[1])))
    except (OSError, ValueError, KeyError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
else:
    # PlatformIO executes this file as a post extra script after resolving sources
    # and libraries. Normal Python imports expose the same hashing function to tests.
    if 'Import' in globals():
        Import('env')
        configure(env)
