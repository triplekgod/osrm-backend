#!/usr/bin/env python3
"""Expose the pinned registry archive through vcpkg's filesystem registry format."""
import json
import pathlib
import sys

registry = pathlib.Path(sys.argv[1])
project = pathlib.Path(sys.argv[2])
baseline = json.loads((registry / 'versions/baseline.json').read_text())['default']
versions = registry / 'local-versions'
versions.mkdir(exist_ok=True)
local_baseline = {}
for manifest in sorted((registry / 'ports').glob('*/vcpkg.json')):
    metadata = json.loads(manifest.read_text())
    name = metadata['name']
    if name not in baseline:
        continue
    field = next(key for key in ('version', 'version-semver', 'version-date', 'version-string')
                 if key in metadata)
    version = metadata[field]
    revision = metadata.get('port-version', 0)
    expected = baseline[name]
    if version != expected['baseline'] or revision != expected.get('port-version', 0):
        raise SystemExit('Registry snapshot disagrees with baseline: ' + name)
    folder = versions / (name[0] + '-')
    folder.mkdir(exist_ok=True)
    entry = {field: version, 'port-version': revision, 'path': '$/ports/' + name}
    (folder / (name + '.json')).write_text(json.dumps({'versions': [entry]}))
    local_baseline[name] = expected
(versions / 'baseline.json').write_text(json.dumps({'default': local_baseline}))
# Keep the original archive's versions directory intact for provenance.
# vcpkg expects the filesystem registry's versions directory at its root.
filesystem = registry / 'filesystem'
filesystem.mkdir(exist_ok=True)
(filesystem / 'ports').symlink_to(registry / 'ports', target_is_directory=True)
(filesystem / 'versions').symlink_to(versions, target_is_directory=True)
config_path = project / 'vcpkg-configuration.json'
config = json.loads(config_path.read_text())
config['default-registry'] = {'kind': 'filesystem', 'path': str(filesystem)}
config_path.write_text(json.dumps(config, indent=2) + '\n')
print('[DEPENDENCIES] Local registry ready: {} pinned ports'.format(len(local_baseline)))
