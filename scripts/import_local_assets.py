#!/usr/bin/env python3
"""Copy locally owned input assets into ignored checkout-local directories.

Nothing is downloaded. CAD and photographs remain local and are not added to Git.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad-root', type=Path,
                        help='Directory containing iimt_ros2_description/ and welding/')
    parser.add_argument('--photos', type=Path,
                        help='Directory containing the 30 original JPEGs')
    parser.add_argument('--workpiece-output', type=Path,
                        help='Completed reconstruction directory containing assets/ and planning/')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--overwrite', action='store_true',
                        help='Replace differing local destination files')
    parser.add_argument('--allow-mismatch', action='store_true',
                        help='Allow input hashes different from the recorded research inputs')
    args = parser.parse_args()
    if not any((args.cad_root, args.photos, args.workpiece_output)):
        parser.error('Specify at least one input directory')

    copies = []
    if args.cad_root:
        data = json.loads((ROOT / 'external_assets_manifest.json').read_text())
        for row in data['files']:
            relative = Path(row['path']).relative_to('urdf')
            copies.append((args.cad_root / relative, ROOT / 'urdf' / relative, row['sha256']))
        # Preserve any provided licensing notices together with local CAD.
        for package in ('iimt_ros2_description', 'welding'):
            folder = args.cad_root / package
            for name in ('LICENSE', 'LICENSE.txt', 'LICENSE.md', 'COPYING', 'NOTICE', 'package.xml'):
                path = folder / name
                if path.is_file():
                    copies.append((path, ROOT / 'urdf' / package / name, None))
    if args.photos:
        data = json.loads((ROOT / 'workpiece-reconstruction/source_manifest.json').read_text())
        for row in data:
            copies.append((args.photos / row['name'],
                           ROOT / 'workpiece-reconstruction/photos' / row['name'], row['sha256']))
    if args.workpiece_output:
        for name in ('assets/scene_metric.usdc', 'assets/photographic_atlas.jpg',
                     'assets/workpiece_completed.ply', 'assets/dense_metric.ply',
                     'assets/completion_report.json', 'planning/seam.json',
                     'planning/calibration.json', 'sfm_to_scene.npy'):
            copies.append((args.workpiece_output / name, ROOT / 'welding7' / name, None))

    errors = []
    mismatches = []
    planned = []
    for source, target, expected in copies:
        if not source.is_file():
            errors.append(f'Missing input: {source}')
            continue
        digest = sha(source)
        if expected and digest != expected:
            mismatches.append(str(source))
        if target.exists():
            if sha(target) == digest:
                continue
            if not args.overwrite:
                errors.append(f'Destination differs: {target}; use --overwrite if intended')
                continue
        planned.append((source, target))
    if mismatches and not args.allow_mismatch:
        errors.extend('Input hash differs: ' + path for path in mismatches)
    if errors:
        parser.exit(1, '\n'.join(errors) + '\nNo files copied.\n')
    if mismatches:
        print(f'WARNING: {len(mismatches)} inputs differ from the recorded research capture/CAD.')
    for source, target in planned:
        print(('Would copy ' if args.dry_run else 'Copy ') + str(target.relative_to(ROOT)))
        if not args.dry_run:
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
    print(f'{len(planned)} files ' + ('validated for copying.' if args.dry_run else 'copied.'))
    if args.cad_root:
        print('Next: run welding7/robot/prepare_assets.py, then import_asset.py and restore_materials.py with Isaac Sim Python.')
    if args.workpiece_output:
        print('Next: replan with welding7/plan_welding_demo.py before running a changed workpiece.')


if __name__ == '__main__':
    main()
