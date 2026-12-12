#!/usr/bin/env python3
"""Validate the actual release payload and relocated native model entrypoint"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile


def digest(stream):
    result=hashlib.sha256()
    for block in iter(lambda:stream.read(1024*1024),b''):result.update(block)
    return result.hexdigest()


def check_relocated_scenes(payload, env):
    # Run only the packaged resolver, Python dependencies, models and native probes
    check = r"""
import sys
from pathlib import Path
payload = Path(sys.argv[1]).resolve()
native = payload / 'native'
sys.path[:0] = [str(payload / 'python'), str(payload / 'apps/launcher/backend')]
from profiles import Inspector
import numpy as np
from scipy.spatial.transform import Rotation
from workspace_scene import SceneRuntime
inspector = Inspector(payload)
manifest = inspector.manifest()
with_rl = 'rl' in manifest['installed_components']
if manifest['rl'] != with_rl or bool(inspector.rl_probe(manifest)) != with_rl:
    raise ValueError('Relocated Robotics Library availability differs from installed components')
for name in ('DM-Arm', 'Seeed-B601-DM', 'Seeed-B601-DM-Soft'):
    config = {'profile': name}
    info = inspector.inspect(config)
    paths = [info['profile_file'], *(info['resources'][key] for key in ('core', 'description', 'hardware'))]
    if not all(Path(path).resolve().is_relative_to(native) and Path(path).is_file() for path in paths):
        raise ValueError('Profile resources escaped installation: ' + name)
    pose = [0.0] * 6
    if with_rl:
        comparison = inspector.compare_rl(config, [0, -0.2, 0.3, 0, 0, 0], info['fingerprint'])
        if not comparison['within_tolerance']:
            raise ValueError('Relocated Robotics Library comparison failed: ' + name)
    model = inspector.model(config, pose)
    if (model['native']['info']['nq'] != 6 or model['native']['info']['nv'] != 6
            or model['description_mismatch']):
        raise ValueError('Invalid six-axis model: ' + name)
    if any('error' in shape for link in model['model']['links'] for shape in link['visuals']):
        raise ValueError('Missing visual geometry: ' + name)
    if not all(Path(path).resolve().is_relative_to(native) for path in model['mesh_files']):
        raise ValueError('Mesh escaped installation: ' + name)
    if name == 'Seeed-B601-DM-Soft':
        # At neutral the finger frames coincide with end_link. Check the actual
        # pad vertices, since even a complete mesh list can face into the wrist
        links = {link['name']: link for link in model['model']['links']}
        frames = {frame['name']: frame for frame in model['native']['state']['frames']}
        end = frames['end_link']
        rotation = Rotation.from_quat(end['quaternion'])
        tcp = rotation.inv().apply(np.subtract(frames['soft_gripper_tcp']['position'], end['position']))
        if not np.allclose(tcp, [0.02383, 0, 0], atol=1e-7):
            raise ValueError('Soft gripper TCP is not at the nominal pad center')
        for side, sign in [('left', 1), ('right', -1)]:
            link = links['finger_' + side + '_link']
            pad = next(v for v in link['visuals'] if v['name'] == side + '_soft_finger_visual')
            mesh, origin = pad['geometry'], pad['origin']
            faces = np.fromfile(mesh['path'], dtype=[('normal', '<f4', 3), ('xyz', '<f4', (3, 3)), ('attr', '<u2')], offset=84)
            vertices = faces['xyz'].reshape(-1, 3) * mesh['scale']
            points = Rotation.from_euler('xyz', origin['rpy']).apply(vertices) + origin['xyz']
            if not (points[:, 0].max() > tcp[0] and (sign * points[:, 1]).min() > 0):
                raise ValueError('Misplaced soft gripper pad: ' + side)
    runtime = SceneRuntime(inspector)
    try:
        scene = runtime.configure({'models': [{'id': 'arm', 'config': config}],
                                   'groups': [{'id': 'main', 'model': 'arm', 'config': config}]})
        sample = runtime.sample({'revision': scene['revision'],
            'models': {'arm': {'mount': {'xyz': [0]*3, 'rpy': [0]*3}}},
            'groups': {'main': {'positions': pose, 'known': True}}})['current']
        if sample['missing'] or sample['unavailable'] or not sample['checked']:
            raise ValueError('Incomplete collision check: ' + name)
        if name == 'Seeed-B601-DM-Soft' and (sample['checked'] != 37 or sample['contacts']):
            raise ValueError('Soft gripper zero-pose collision matrix mismatch')
        if name == 'DM-Arm' and (len(runtime.native_config['models'][0]['excluded_pairs']) != 17
                                or sample['checked'] != 19 or sample['contacts']):
            raise ValueError('DM-Arm zero-pose collision matrix mismatch')
    finally:
        runtime.close()
"""
    isolated = {k: v for k, v in env.items() if not k.startswith('SERIAL_ARM_')}
    native = payload / 'native'
    isolated.update(SERIAL_ARM_BUNDLE_PREFIX=str(native), PATH='/usr/bin:/bin',
                    LD_LIBRARY_PATH=os.pathsep.join(str(native / d) for d in ('lib', 'lib64')))
    result = subprocess.run(['/usr/bin/python3', '-I', '-S', '-B', '-c', check, str(payload.resolve())],
                            cwd=payload, env=isolated, text=True, capture_output=True, timeout=60)
    if result.returncode:
        raise ValueError('Relocated Profile scene failed: ' + result.stderr[-1800:])


def validate_payload(payload, *, with_rl, version):
    from stage import RL_PROBE, clean_runtime_environment, development_path, validate_python_payload
    unwanted = next((path for path in payload.rglob('*') if development_path(path.name)), None)
    if unwanted is not None:
        raise ValueError('Development content in packaged resources: ' + str(unwanted.relative_to(payload)))
    receipt=json.loads((payload/'build-receipt.json').read_text())
    for name, expected in receipt['files'].items():
        target=(payload/name).resolve()
        if not target.is_relative_to(payload.resolve()) or not target.is_file():
            raise ValueError('Missing payload resource: '+name)
        with target.open('rb') as stream:
            if digest(stream)!=expected:raise ValueError('Payload hash mismatch: '+name)
    for name in ('pybind11.txt','pinocchio.txt','coal.txt','eigenpy.txt'):
        if not (payload/'licenses'/name).is_file():raise ValueError('Missing dependency notice: '+name)
    env=clean_runtime_environment()
    native=payload/'native'
    runtime = json.loads((payload / 'runtime.json').read_text())
    if runtime.get('rl') is not with_rl or (native / 'bin' / RL_PROBE).is_file() != with_rl:
        raise ValueError('Packaged Robotics Library selection differs from the installation')
    if with_rl:
        notice = payload / 'licenses/rl.txt'
        if not notice.is_file() or not notice.read_bytes().strip():
            raise ValueError('Missing dependency notice: rl.txt')
    config=native/'share/dm_arm_description/config/core/dm_arm.yaml'
    result=subprocess.run([str(native/'bin/serial_arm_model_probe'),'--config',str(config)],
        env=env,capture_output=True,text=True,timeout=30)
    if result.returncode:raise ValueError('Relocated model probe failed: '+result.stderr[-1800:])
    model=json.loads(result.stdout)
    if not model.get('ok'):raise ValueError('Relocated model probe returned failure')
    scene = subprocess.run([str(native / 'bin/serial_arm_scene_probe')], env=env, capture_output=True,
                           text=True, timeout=10, input='{"configure":{"models":[]}}\n{"models":{}}\n')
    replies = scene.stdout.splitlines()
    if scene.returncode or len(replies) != 2 or not all(json.loads(line).get('ok') for line in replies):
        raise ValueError('Relocated scene probe failed: ' + scene.stderr[-1800:])
    check_relocated_scenes(payload, env)
    validate_python_payload(payload, version)
    return receipt


def check_asar(root, asar, version):
    from stage import development_path
    script=r"""
const fs=require('node:fs'), path=require('node:path');
const root=process.argv[1],archive=process.argv[2];
const asar=require(path.join(root,'packaging/linux/node_modules/@electron/asar'));
const manifest=JSON.parse(asar.extractFile(archive,'package.json'));
if(manifest.version!==process.argv[3])throw new Error('Incorrect packaged application version');
for(const name of ['@xterm/xterm/css/xterm.css','@xterm/xterm/lib/xterm.js','@xterm/addon-fit/lib/addon-fit.js']) {
  asar.statFile(archive,'node_modules/'+name);
}
function visit(directory) {
  for(const entry of fs.readdirSync(directory,{withFileTypes:true})) {
    const file=path.join(directory,entry.name);
    if(entry.isDirectory())visit(file);
    else {
      const relative=path.relative(path.join(root,'apps/launcher'),file);
      const actual=asar.extractFile(archive,relative);
      if(!actual.equals(fs.readFileSync(file)))throw new Error('ASAR source mismatch: '+relative);
    }
  }
}
visit(path.join(root,'apps/launcher/desktop'));
visit(path.join(root,'apps/launcher/renderer'));
process.stdout.write(JSON.stringify(asar.listPackage(archive)));
"""
    result = subprocess.run(['node', '-e', script, str(root), str(asar), version],
                            check=True, timeout=60, capture_output=True, text=True)
    for name in json.loads(result.stdout):
        if any(development_path(part) for part in Path(name).parts):
            raise ValueError('Development content in app.asar: ' + name)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--deb',type=Path,required=True)
    parser.add_argument('--appimage',type=Path,required=True)
    parser.add_argument('--with-ros2', action='store_true')
    args=parser.parse_args()
    from stage import core_version, read_manifest
    read_manifest(args.root.resolve(), args.with_ros2)
    version = core_version(args.root)
    deb_version = subprocess.check_output(['dpkg-deb', '--field', str(args.deb), 'Version'], text=True).strip()
    if deb_version != version:
        raise ValueError('Incorrect deb version: ' + deb_version)
    installation=json.loads((args.root/'.install/manifest.json').read_text())
    with_rl = installation.get('rl') is True
    with tempfile.TemporaryDirectory(prefix='serialarm-release-check-') as temporary:
        folder=Path(temporary)
        # dpkg extracts generated assets into an isolated directory, never into the host installation
        deb=folder/'deb'
        subprocess.run(['dpkg-deb','--extract',str(args.deb.resolve()),str(deb)],check=True,timeout=120)
        deb_app=next((deb/'opt').iterdir())
        deb_payload=deb_app/'resources/serial-arm'
        receipt=validate_payload(deb_payload, with_rl=with_rl, version=version)
        if (receipt['source']['native']!=installation['native_receipt']['source_sha256'] or
                receipt['source']['gui']!=installation['gui_source_sha256']):
            raise ValueError('Release payload does not match the verified current installation')
        check_asar(args.root.resolve(),deb_app/'resources/app.asar',version)
        # Runtime binaries may contain the SquashFS magic in their own code or strings
        offset_result=subprocess.run([str(args.appimage.resolve()),'--appimage-offset'],
                                     capture_output=True,text=True,timeout=15,check=True)
        offset=int(offset_result.stdout.strip())
        with args.appimage.open('rb') as stream:
            stream.seek(offset)
            if stream.read(4)!=b'hsqs':raise ValueError('AppImage filesystem is missing')
        appimage=folder/'appimage'
        unpack=subprocess.run(['unsquashfs','-no-progress','-o',str(offset),'-d',str(appimage),str(args.appimage.resolve())],
                              capture_output=True,text=True,timeout=120)
        if unpack.returncode:raise ValueError('AppImage extraction failed: '+unpack.stderr[-1200:])
        other=validate_payload(appimage/'resources/serial-arm', with_rl=with_rl, version=version)
        if receipt!=other:raise ValueError('deb and AppImage contain different native payloads')
        if (deb_app/'resources/app.asar').read_bytes()!=(appimage/'resources/app.asar').read_bytes():
            raise ValueError('deb and AppImage contain different GUI payloads')
        print('RELEASE_PAYLOAD_PASS')

if __name__=='__main__':main()
