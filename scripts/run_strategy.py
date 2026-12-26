"""Run a selected expert in its own process and uniquely owned directory."""
from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import sys
import subprocess

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
from ddevsim.runtime.registry import load_strategy
from ddevsim.runtime.run_workspace import claim_run, run_worker, sha256_file, write_run_manifest
from ddevsim.scenarios.approach import approach_distance, select_expert
from ddevsim.vehicle_profiles.tuned_ii import CENTERED_PAYLOAD_PROFILE_ID, DEFAULT_PROFILE, vehicle_identity


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--strategy', required=True, choices=('wheel_lift', 'shallow_press', 'auto'))
    parser.add_argument('--case', required=True)
    parser.add_argument('--run-id', default=None)
    parser.add_argument('--manifest', type=Path)
    parser.add_argument('--reference-model', type=Path)
    parser.add_argument('--approach-distance-m', type=float)
    parser.add_argument('--lift-scene', type=Path, help='single-track wheel_lift scene JSON')
    parser.add_argument('--efficiency-profile', choices=('efficient', 'responsive'),
                        help='override the wheel_lift cycle timing profile')
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--demonstration-config', type=Path,
                        help='optional five-camera demonstration configuration')
    parser.add_argument('--dynamics-episode-id', type=str,
                        help='optional RAM-only dynamics upload from the selected expert worker')
    parser.add_argument('--lift-training-capture', action='store_true')
    parser.add_argument('--engineering-profile', choices=('e1','slow','fast','compression'))
    args,extra = parser.parse_known_args(argv)
    if args.lift_training_capture and (args.strategy != 'wheel_lift' or args.lift_scene is None or
                                       args.dynamics_episode_id or args.demonstration_config):
        parser.error('--lift-training-capture needs wheel_lift and --lift-scene, without legacy recorders')
    try:
        distance_m = approach_distance(args.approach_distance_m)
    except ValueError as exc:
        parser.error(str(exc))
    scene_route = None
    if args.strategy == 'auto' and '--sampling-r7' not in extra:
        # Preserve the legacy nominal demo when its exact whitelist applies.
        nominal = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
        nominal.add_argument('--depth-m', required=True, type=float)
        nominal.add_argument('--length-m', type=float, default=.8)
        nominal.add_argument('--width-m', type=float, default=1.8 if args.case == 'wide' else .9)
        dims, options = nominal.parse_known_args(extra)
        try:
            select_expert(args.case, dims.depth_m, dims.length_m, dims.width_m)
        except ValueError:
            extra.append('--sampling-r7')
        else:
            if options or .06 <= dims.depth_m <= .09:
                extra.append('--sampling-r7')
    if args.strategy == 'auto' and '--sampling-r7' in extra:
        from ddevsim.scenarios.sampling import expert_for, REVISION
        from ddevsim.runtime.run_workspace import validate_identifier
        if any((args.manifest, args.reference_model, args.lift_scene, args.efficiency_profile,
                args.engineering_profile, args.demonstration_config, args.dynamics_episode_id)):
            parser.error('R7 uses the release E1 configuration')
        scene = argparse.ArgumentParser(add_help=False,allow_abbrev=False)
        scene.add_argument('--sampling-r7', action='store_true')
        scene.add_argument('--depth-m', type=float, required=True)
        scene.add_argument('--length-m', type=float, default=.8)
        scene.add_argument('--width-m', type=float, default=1.8 if args.case == 'wide' else .9)
        scene.add_argument('--offset-cm', type=int, default=0)
        scene.add_argument('--hold-speed-kph',type=float)
        geom=scene.parse_args(extra)
        values=[geom.length_m*100,geom.width_m*100,geom.depth_m*100,geom.offset_cm,distance_m]
        if any(abs(v-round(v))>1e-7 for v in values):
            parser.error('use whole centimetres and whole metres of approach')
        row=list(map(round,values))
        coverage=args.case
        try:
            args.strategy=expert_for(coverage,row)
            scene_route=dict(coverage=coverage,geometry=row,scope=REVISION,selected_strategy=args.strategy)
            if args.strategy=='shallow_press':
                from plan_shallow_press_batch import hold_job
                if geom.hold_speed_kph is None:
                    from ddevsim.scenarios.sampling import SPEED_BANDS
                    geom.hold_speed_kph = SPEED_BANDS[row[2]][0]
                extra,_=hold_job(coverage,'preflight',row,geom.hold_speed_kph)
                # Approach is already forwarded by this launcher.
                i=extra.index('--approach-distance-m')
                del extra[i:i+2]
            else:
                from ddevsim.strategies.wheel_lift.lift_scene import LiftScene
                if geom.hold_speed_kph is not None:
                    parser.error('lift speed is set by the release manifest')
                args.case='seed_repeat'
                args.run_id=args.run_id or datetime.now().strftime('auto_%Y%m%d_%H%M%S_%f')
                validate_identifier(args.run_id)
                payload=vars(LiftScene(coverage.split('_')[0],*row[:4]))
                if args.dry_run:
                    print(json.dumps(dict(scene_route=scene_route,lift_scene=payload)))
                    return 0
                folder=ROOT/'runs/_plans/auto_r7'
                folder.mkdir(parents=True,exist_ok=True)
                args.lift_scene=folder/(args.run_id+'.json')
                with args.lift_scene.open('x',encoding='utf8') as stream:
                    json.dump(payload,stream)
                args.lift_training_capture=True
                extra=[]
        except ValueError as exc:
            parser.error(str(exc))
    elif args.strategy == 'auto':
        if args.lift_scene is not None:
            parser.error('--lift-scene uses explicit --strategy wheel_lift')
        scene = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
        scene.add_argument('--depth-m', required=True, type=float)
        scene.add_argument('--length-m', type=float, default=.8)
        scene.add_argument('--width-m', type=float)
        dimensions = scene.parse_args(extra)
        width = dimensions.width_m if dimensions.width_m is not None else (1.8 if args.case == 'wide' else .9)
        try:
            route = select_expert(args.case, dimensions.depth_m, dimensions.length_m, width)
        except ValueError as exc:
            parser.error(str(exc))
        if args.manifest or args.reference_model:
            parser.error('automatic scene routing uses the nominal strategy configurations')
        scene_route = dict(coverage=args.case, depth_m=dimensions.depth_m, length_m=dimensions.length_m,
                           width_m=width, selected_strategy=route.strategy, selected_case=route.case)
        args.strategy, args.case = route.strategy, route.case
        # Preserve the automatic geometry whitelist. Shallow speed is now chosen by E1.
        extra = [] if route.strategy == 'wheel_lift' else [
            '--depth-m', str(dimensions.depth_m), '--length-m', str(dimensions.length_m),
            '--width-m', str(width), '--adaptive-speed', '--shallow-model', 'tandem',
        ]
    if args.strategy=='shallow_press':
        if args.lift_scene is not None:
            parser.error('--lift-scene is for wheel_lift')
        if args.efficiency_profile is not None:
            parser.error('--efficiency-profile is for wheel_lift')
        if args.manifest or args.reference_model:
            parser.error('shallow_press uses --config and explicit --depth-m, not wheel_lift manifests')
        run_id=args.run_id or datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        command=[sys.executable,str(ROOT/'scripts/run_shallow_preview.py'),
                 '--case',args.case,'--run-id',run_id]
        if args.approach_distance_m is not None or '--adaptive-speed' not in extra or scene_route and scene_route.get('scope'):
            command+=['--approach-distance-m',str(distance_m)]
        command+=extra
        if args.engineering_profile:
            command.extend(('--engineering-profile', args.engineering_profile))
        if args.demonstration_config:
            command+=['--demonstration-config',str(args.demonstration_config.resolve())]
        if args.dynamics_episode_id:
            command+=['--dynamics-episode-id',args.dynamics_episode_id]
        # Validate geometry/options in a separate process before claiming output.
        checked=subprocess.run(command+['--dry-run'],cwd=ROOT,capture_output=True,text=True)
        if checked.returncode:
            print(checked.stderr,file=sys.stderr);return checked.returncode
        if args.dry_run:
            if scene_route and scene_route.get('scope'):
                print(json.dumps(dict(json.loads(checked.stdout), scene_route=scene_route)))
            else:
                print(checked.stdout,end='')
            return 0
        run=claim_run(ROOT/'runs',args.strategy,args.case,run_id)
        command+=['--claimed-output']
        with (run/'run.log').open('x',encoding='utf-8') as log:
            process=subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        record=json.loads((run/'run_manifest.json').read_text(encoding='utf-8'))
        record.update(argv=command,process_exit_code=process.returncode)
        if scene_route is not None:
            record['scene_route'] = scene_route
        if process.returncode and record.get('run_status')!='ERROR':
            record.update(run_status='ERROR',task_status='ERROR',acceptance_pass=False)
        write_run_manifest(run,record)
        print('Run directory:',run)
        print('Simulation screen:',record.get('task_status'),'Full safety acceptance:',record.get('acceptance_pass',False))
        return process.returncode or (0 if record.get('simulation_pass') else 1)
    if extra:parser.error('unrecognized arguments: '+' '.join(extra))
    if not load_strategy(args.strategy).implemented:
        parser.error('shallow_press control law is not implemented; use prepare_strategy_case.py to prepare scenes')
    # Import only after strategy selection. All options retain the verified launcher semantics.
    from ddevsim.strategies.wheel_lift.verified_cli import build_command
    default_release = args.case == 'seed_repeat' and not (
        args.reference_model or args.demonstration_config or args.dynamics_episode_id)
    if args.manifest is None and default_release:
        path = ROOT / 'configs/wheel_lift/centered_payload_release.json'
        if args.lift_scene is None:
            args.lift_scene = ROOT / 'scenarios/wheel_lift/right_nominal.json'
    else:
        path = args.manifest or ROOT / 'configs/wheel_lift/recommended.json'
    path = path.resolve()
    manifest = json.loads(path.read_text(encoding='utf-8'))
    if manifest.get('strategy_id', 'wheel_lift') != args.strategy:
        parser.error('manifest belongs to another strategy')
    profile = args.efficiency_profile
    if profile is None and args.manifest is None and args.case == 'seed_repeat':
        profile = 'responsive'
    if profile is not None and args.case in manifest['cases']:
        manifest['cases'][args.case]['options']['efficiency-profile'] = profile
    run_id = args.run_id or datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    proposed = ROOT / 'runs' / args.strategy / args.case / run_id
    try:
        command = build_command(manifest, args.case, proposed, args.reference_model)
    except ValueError as exc:
        parser.error(str(exc))
    command.extend(('--claimed-output', '--approach-distance-m', str(distance_m)))
    if args.lift_scene is not None:
        from dataclasses import asdict
        from ddevsim.strategies.wheel_lift.lift_scene import LiftScene
        try:
            lift_scene = LiftScene.read(args.lift_scene)
        except (OSError, TypeError, ValueError) as exc:
            parser.error(str(exc))
        command.extend(('--lift-scene', str(args.lift_scene.resolve())))
    if args.dynamics_episode_id:
        command += ['--dynamics-episode-id', args.dynamics_episode_id]
    if args.demonstration_config:
        from ddevsim.demonstration.cameras import load_config
        capture_config = load_config(args.demonstration_config)
        command += ['--demonstration-config', str(args.demonstration_config.resolve())]
    if args.lift_training_capture:
        command.append('--lift-training-capture')
    if args.engineering_profile:
        command.extend(('--engineering-profile', args.engineering_profile))
    record = {'strategy_id': args.strategy, 'case_id': args.case, 'run_id': run_id,
              'output': str(proposed), 'argv': command, 'manifest_sha256': sha256_file(path),
              'effective_options': {**manifest['common'], **manifest['cases'][args.case]['options']},
              'vehicle_profile_id': DEFAULT_PROFILE.profile_id,
              'input_capability': 'torque4_force4_steering', 'wheel_order': ['FL', 'FR', 'RL', 'RR'],
              'solver_step_s': .0005, 'control_period_s': .02,
              'source_assets': {}, 'scope': manifest['scope']}
    options = record['effective_options']
    if not options.get('centered-payload-trial'):
        if args.lift_training_capture:
            parser.error('legacy plant unavailable for training; use centered_payload_release.json')
        record['legacy_diagnostic'] = True
        print('Legacy diagnostic: inherited braking and built-in tires. Do not use for training.',
              file=sys.stderr)
    if options.get('centered-payload-trial'):
        if args.lift_scene is None or args.demonstration_config or args.dynamics_episode_id:
            parser.error('centered payload trial requires --lift-scene and is not released for collection')
        from ddevsim.vehicle_profiles.tandem.identity import recipe
        record['contact_recipe'] = recipe()
        record['vehicle_profile_id'] = CENTERED_PAYLOAD_PROFILE_ID
    if args.lift_scene is not None:
        record['lift_scene'] = asdict(lift_scene)
        record['source_assets'][str(args.lift_scene.resolve())] = sha256_file(args.lift_scene)
    options['approach-distance-m'] = distance_m
    if scene_route is not None:
        record['scene_route'] = scene_route
    if args.demonstration_config:
        record['source_assets'][str(args.demonstration_config.resolve())] = sha256_file(args.demonstration_config)
        record['demonstration_config'] = capture_config
    for name in ('support-allocation-gains', 'contact-gain-bundle'):
        if name in options:
            asset = ROOT / options[name]
            record['source_assets'][str(asset)] = sha256_file(asset)
    for asset in (DEFAULT_PROFILE.source_dir / 'run_all.par',
                  DEFAULT_PROFILE.source_dir / 'simfile.sim',
                  ROOT / 'evidence/static_fr_ii/preload_trace.csv.gz',
                  ROOT / 'evidence/static_fr_ii/swing_support_gain.json',
                  ROOT / 'evidence/static_fr_ii/gain_matrix.json',
                  ROOT / 'evidence/static_fr_ii/lift_reference.csv.gz'):
        record['source_assets'][str(asset)] = sha256_file(asset)
    if args.reference_model:
        record['source_assets'][str(args.reference_model.resolve())] = sha256_file(args.reference_model)
    print(json.dumps(record, ensure_ascii=False, indent=2), flush=True)
    if args.dry_run:
        return 0
    run_dir = claim_run(ROOT / 'runs', args.strategy, args.case, run_id)
    claim = json.loads((run_dir / 'run_manifest.json').read_text(encoding='utf-8'))
    write_run_manifest(run_dir, {**claim, **record})
    (run_dir / 'control_config.json').write_text(json.dumps(options, indent=2) + '\n', encoding='utf-8')
    # Generated config is allowed by the owned-output worker check; it is immutable input provenance.
    code = run_worker(command, run_dir=run_dir, cwd=ROOT)
    if (run_dir / 'model/run_all.par').is_file():
        record = json.loads((run_dir / 'run_manifest.json').read_text(encoding='utf-8'))
        record['vehicle_sha256'] = vehicle_identity(run_dir / 'model/run_all.par')
        callback = run_dir / 'contact_callback.json'
        if callback.is_file():
            record['contact_callback'] = json.loads(callback.read_text(encoding='utf-8'))
            record.setdefault('generated_assets', {})['contact_callback.json'] = sha256_file(callback)
        tire = run_dir / 'model/tire_comparison.tir'
        if tire.is_file():
            record.setdefault('generated_assets', {})['model/tire_comparison.tir'] = sha256_file(tire)
        write_run_manifest(run_dir, record)
    print('Run directory:', run_dir)
    print('Worker exit:', code, '(details in run.log)')
    if args.demonstration_config and capture_config['enabled'] and (run_dir / 'result.json').exists():
        from ddevsim.demonstration.capture import capture_episode
        record = json.loads((run_dir / 'run_manifest.json').read_text(encoding='utf-8'))
        try:
            collected = capture_episode(run_dir, capture_config)
            record['demonstration'] = {
                'status': collected['collection_status'],
                'trainable': collected['trainable'],
                'episode': 'demonstration/episode/episode.json',
            }
            if collected['collection_status'] != 'PASS':
                code = code or 2
        except Exception as exc:
            record['demonstration'] = {'status': 'ERROR', 'trainable': False, 'error': repr(exc)}
            code = code or 2
            print('Demonstration collection failed:', exc)
        write_run_manifest(run_dir, record)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
