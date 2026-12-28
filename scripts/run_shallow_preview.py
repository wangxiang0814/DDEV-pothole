"""Native expert-two preview/feedforward/feedback worker; one process per run."""
import argparse
import csv
from dataclasses import asdict, replace
import json
from pathlib import Path
import re
import sys
import tempfile
import hashlib
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from ddevsim.cosim import run_stepwise
from ddevsim.vehicle_profiles.tandem import study
from ddevsim.runtime.contracts import StrategyContext
from ddevsim.runtime.run_workspace import claim_run,sha256_file,write_run_manifest
from ddevsim.scenarios.pit import load_case
from ddevsim.scenarios.approach import DEFAULT_INITIAL_DISTANCE_M, DRY_ROAD_FRICTION
from ddevsim.scenarios.builder import prepare_case
from ddevsim.vehicle_profiles.tuned_ii import DEFAULT_PROFILE, CENTERED_PAYLOAD_PROFILE
from ddevsim.strategies.shallow_press.config import ShallowPressConfig
from ddevsim.strategies.shallow_press.controller import ShallowPressStrategy
from ddevsim.strategies.shallow_press.native import NativePreviewBridge,release_constant_brake,contact_patch_comparison,low_speed_comparison
from ddevsim.strategies.shallow_press.assessment import assess,read_native_log,capability_diagnostic,model_diagnostic_result


def freeze_run_inputs(run,manifest):
    """Refresh generated hashes and make an immutable, non-circular identity."""
    manifest['prepared_assets']=dict(manifest['generated_assets'])
    names=list(manifest['generated_assets'])
    if (run/'model/tire_comparison.tir').exists():names.append('model/tire_comparison.tir')
    manifest['generated_assets']={name:sha256_file(run/name) for name in names}
    parent=manifest['vehicle']
    comparison=manifest.get('comparison_vehicle')
    recipe=dict(parent_vehicle_sha256=parent['vehicle_sha256'],
        comparison=None if comparison is None else {k:v for k,v in comparison.items() if k not in ('ascii_stage','vehicle_sha256')})
    plant=dict(parent_profile_id=parent['profile_id'],parent_vehicle_sha256=parent['vehicle_sha256'],
        same_vehicle_as_parent=comparison is None,comparison=comparison,
        recipe_sha256=hashlib.sha256(json.dumps(recipe,sort_keys=True).encode('utf-8')).hexdigest())
    manifest['plant']=plant
    if 'aligned_training' in manifest:
        manifest['aligned_training']['plant_recipe_sha256'] = plant['recipe_sha256']
        if comparison is not None:
            manifest['aligned_training']['tire_sha256'] = comparison['tire_sha256']
    provenance={k:manifest[k] for k in ('plant','generated_assets','source_sha256','effective_config','diagnostic_options')}
    if 'capability' in manifest:provenance['capability']=manifest['capability']
    if 'aligned_training' in manifest:
        provenance['aligned_training'] = manifest['aligned_training']
    with (run/'input_provenance.json').open('x',encoding='utf-8') as stream:
        json.dump(provenance,stream,ensure_ascii=False,indent=2)
    manifest['input_provenance_sha256']=sha256_file(run/'input_provenance.json')
    return plant


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case',required=True,choices=['right_track','left_track','wide'])
    p.add_argument('--depth-m',required=True,type=float)
    p.add_argument('--run-id',required=True)
    p.add_argument('--speed-kph',type=float)
    p.add_argument('--passive-suspension',action='store_true',
                   help='diagnostic speed-hold run with all four active forces disabled')
    p.add_argument('--hold-speed-kph',type=float,help='R5 tandem constant passage speed in km/h')
    p.add_argument('--hold-damping',type=float,help='experimental damper compensation fraction 0..0.5')
    p.add_argument('--crossing-kph',type=float)
    p.add_argument('--adaptive-speed',action='store_true',
                   help='choose one target speed and adaptive suspension settings from pit geometry')
    p.add_argument('--length-m',type=float,default=.8)
    p.add_argument('--width-m',type=float)
    p.add_argument('--center-y-m',type=float,help='explicit pit lateral centre for aligned sampling')
    p.add_argument('--approach-distance-m',type=float,
                   help='initial distance; fixed-speed runs size the approach automatically if omitted')
    p.add_argument('--friction',type=float,default=DRY_ROAD_FRICTION,choices=[DRY_ROAD_FRICTION])
    p.add_argument('--duration-s',type=float)
    p.add_argument('--mode',choices=['full','passive','traction','suspension'])
    p.add_argument('--step-s',type=float,choices=[.0005,.00025,.000125,.0001,.00005,.00002,.00001],default=.0005)
    p.add_argument('--delay-s',type=float,help='body feedback delay, defaults to 0.04 in adaptive mode')
    p.add_argument('--motor-delay-s',type=float,default=.002)
    p.add_argument('--contact-length-m',type=float,default=0,
                   help='independent comparison plant only; 0 preserves shared point contact')
    p.add_argument('--tyre-low-speed-m-s',type=float,default=None,
                   help='independent comparison only; SI converted to native km/h')
    p.add_argument('--tire-model',choices=['internal','mf52_compare','mf52_research'],default='mf52_research',
                   help='user-adopted expert-two research baseline; internal retains original plant')
    p.add_argument('--config',type=Path)
    p.add_argument('--mf52-operating-mode',type=int,choices=[3104,3114,3124,3534,3544],default=3114,
                   help='non3114 modes are unadopted model diagnostics, never baseline acceptance')
    p.add_argument('--diagnostic-torque-rate-nm-s',type=float)
    p.add_argument('--model-diagnostic',action='store_true',help='explicit unadopted model comparison; never a baseline pass')
    p.add_argument('--shallow-model', choices=('auto','tandem','native'), default='auto',
                   help='Use tandem envelope and lip preview for adaptive E1, or reproduce native 3114')
    p.add_argument('--road-callback',choices=['none','passthrough','circle'],default='none',
                   help='unadopted official road-query interface comparison; never baseline acceptance')
    p.add_argument('--probe',action='store_true')
    p.add_argument('--coast-contact-probe',action='store_true',
                   help='diagnostic: remove all commands before entry, never an expert acceptance run')
    p.add_argument('--claimed-output',action='store_true',help=argparse.SUPPRESS)
    p.add_argument('--demonstration-config',type=Path)
    p.add_argument('--dynamics-episode-id',type=str,
                   help='optional RAM-only dynamics upload through configured SSH')
    p.add_argument('--aligned-training-capture', action='store_true',
                   help='capture the 50 Hz wheel-lift schema on the centered vehicle; MF52 is the default')
    p.add_argument('--aligned-speed-cap-kph', type=float,
                   help='validated speed ceiling for an aligned sampling geometry')
    p.add_argument('--sampling-r7', action='store_true', help='fixed single-track handoff and hold-speed capture')
    p.add_argument('--dry-run',action='store_true')
    p.add_argument('--engineering-profile')
    p.add_argument('--tire-study', choices=tuple(study.VARIANTS), help='diagnostics only, no training files')
    a=p.parse_args(argv)
    if a.tire_study and not a.sampling_r7:
        p.error('sensitivity runs require explicit R7 hold mode')
    if a.aligned_training_capture and a.tire_model=='mf52_research' and not a.engineering_profile:
        a.engineering_profile = 'e1'
    if a.engineering_profile and (not a.aligned_training_capture or a.tire_model!='mf52_research'):
        p.error('engineering requires aligned MF52 capture')
    aligned = a.aligned_training_capture
    if a.passive_suspension and (a.hold_speed_kph is None or not aligned or a.dynamics_episode_id):
        p.error('passive reference requires aligned hold-speed diagnostics')
    if a.hold_damping is not None and (a.hold_speed_kph is None or not 0. <= a.hold_damping <= .5):
        p.error('hold damping requires constant speed and a fraction in 0..0.5')
    if a.hold_speed_kph is not None and not a.adaptive_speed:
        p.error('constant speed requires the R5 adaptive suspension')
    if a.aligned_speed_cap_kph is not None and (
            not aligned or not .6 <= a.aligned_speed_cap_kph <= 25.):
        p.error('an aligned speed cap requires aligned capture and must be within 0.6–25 km/h')
    if a.sampling_r7 and not (aligned and a.hold_speed_kph is not None and a.engineering_profile == 'e1'
                              and a.shallow_model == 'tandem' and not a.passive_suspension):
        p.error('R7 requires active E1 tandem hold capture')
    max_depth = .06 if a.case == 'wide' else (.09 if a.sampling_r7 else .08)
    if aligned:
        if a.depth_m > max_depth:
            p.error('aligned shallow capture caps depth at 6 cm wide and 8 cm for one track (9 cm for R7)')
        if (not a.adaptive_speed or a.tire_model not in ('internal','mf52_research') or
                a.mf52_operating_mode != 3114 or a.step_s != .0005 or
                a.approach_distance_m not in range(10, 16) or
                a.mode not in (None, 'full') or a.dynamics_episode_id or a.demonstration_config or
                a.probe or a.coast_contact_probe or a.model_diagnostic or a.contact_length_m or
                a.tyre_low_speed_m_s is not None or a.road_callback != 'none' or
                a.diagnostic_torque_rate_nm_s is not None):
            p.error('aligned capture needs adaptive full control, MF52 3114 or internal tires, 0.5 ms steps, and a 10–15 m integer start')
    elif a.center_y_m is not None:
        p.error('--center-y-m is for aligned sampling')
    if not 0<a.depth_m<=.20 or (a.duration_s is not None and not 20<=a.duration_s<=180):
        p.error('invalid research scene envelope')
    if ((a.delay_s is not None and not 0<=a.delay_s<=.08) or not 0<=a.motor_delay_s<=.08
            or not 0<=a.contact_length_m<=.3):
        p.error('invalid delay or comparison geometry')
    if a.tyre_low_speed_m_s is not None and not 0<a.tyre_low_speed_m_s<=2:p.error('invalid tyre low speed')
    if a.tire_model!='internal' and (a.tyre_low_speed_m_s is not None or a.contact_length_m):
        p.error('external comparison defines its own contact/low-speed model; cannot combine internal patches')
    if a.tire_model=='internal' and a.mf52_operating_mode!=3114:p.error('external operating mode needs external tire')
    if a.road_callback!='none' and (a.tire_model!='mf52_research' or a.mf52_operating_mode not in (3104,3114) or a.contact_length_m or a.tyre_low_speed_m_s is not None or a.probe or a.coast_contact_probe):
        p.error('road callback needs isolated MF52-3104/3114 with no other contact modifications or actuator probes')
    capture=None
    if a.demonstration_config:
        from ddevsim.demonstration.cameras import load_config
        capture=load_config(a.demonstration_config)
    if a.adaptive_speed and a.config is None:
        a.config=ROOT/'configs/shallow_press/adaptive_traction_priority.json'
    config=json.loads(a.config.read_text(encoding='utf-8')) if a.config else {}
    if a.adaptive_speed:
        config['policy']='adaptive_speed'
    priority = config.get('traction_priority', False)
    profile = CENTERED_PAYLOAD_PROFILE if aligned or priority else DEFAULT_PROFILE
    if (priority and a.adaptive_speed and not aligned and a.tire_model == 'mf52_research'
            and a.mf52_operating_mode == 3114 and a.step_s == .0005 and not a.probe
            and not a.coast_contact_probe and not config.get('flat_exit_brake')
            and not a.model_diagnostic and a.road_callback == 'none' and not a.dynamics_episode_id):
        a.engineering_profile = 'e1'
    if priority:
        if a.depth_m > max_depth:
            p.error('traction-priority study caps depth at 6 cm wide and 8 cm for one track (9 cm for R7)')
        if a.approach_distance_m is None:
            a.approach_distance_m = 10.
        if a.approach_distance_m not in range(10, 16):
            p.error('traction-priority starts must match the 10 to 15 m integer wheel-lift range')
    if config.get('flat_exit_brake') and (a.probe or a.coast_contact_probe or a.dynamics_episode_id or a.demonstration_config):
        p.error('flat-exit brake runs use the native diagnostic action layout')
    if a.delay_s is None:
        a.delay_s=.04 if config.get('policy')=='adaptive_speed' else 0.
    template=ROOT/('scenarios/shallow_press/'+a.case+'.json')
    width=a.width_m if a.width_m is not None else (1.8 if a.case=='wide' else .9)
    dimensions=dict(depth_m=a.depth_m,length_m=a.length_m,width_m=width,center_y_m=a.center_y_m,profile=profile)
    if config.get('policy')=='adaptive_speed':
        if a.speed_kph is not None or a.crossing_kph is not None:
            p.error('adaptive speed selects its own reference; remove speed overrides')
        from ddevsim.strategies.shallow_press.adaptive_speed import configure_adaptive
        try:
            geometry=load_case(template,**dimensions).geometry
            tuning = config.pop('adaptive', {})
            if aligned or priority:
                from ddevsim.strategies.shallow_press.aligned_capture import approach_speed_cap
                cap = tuning.get('speed_cap_kph', 25.)
                if not .6 <= cap <= 25.:
                    raise ValueError('adaptive speed cap exceeds the research range')
                if a.aligned_speed_cap_kph is not None:
                    cap = min(cap, a.aligned_speed_cap_kph)
                if a.hold_speed_kph is None and a.engineering_profile and priority and a.depth_m > .04:
                    # Reduce exit shock for large steps. Slowing the small
                    # ones increased measured loaded wheel-speed error.
                    severity = min(1., (a.depth_m - .04) / .02)
                    cap = min(cap, round(5. - 1.75 * severity, 3))
                tuning['speed_cap_kph'] = approach_speed_cap(config, a.approach_distance_m, cap)
            config,a.speed_selection=configure_adaptive(a.case,asdict(geometry),config,tuning,hold_kph=a.hold_speed_kph)
            if a.engineering_profile and priority:
                from ddevsim.strategies.shallow_press.adaptive_speed import edge_reference
                config['edge_speed_kph'] = a.speed_selection['edge_speed_kph'] = edge_reference(a.speed_selection)
            if a.hold_speed_kph is not None:
                from ddevsim.strategies.shallow_press.speed_hold import REVISION
                config['edge_speed_kph'] = a.speed_selection['edge_speed_kph'] = a.hold_speed_kph
                damping = .50 if a.hold_damping is None else a.hold_damping
                config['event']['edge_damper_compensation'] = damping
                a.speed_selection.update(controller_revision=REVISION,damper_fraction=damping,
                                         passive_reference=a.passive_suspension)
            if aligned or priority:
                a.speed_selection['approach_speed_cap_kph'] = tuning['speed_cap_kph']
        except (ValueError,TypeError) as exc:
            p.error(str(exc))
    if config.get('policy') == 'fixed_speed' and a.speed_kph is not None and a.crossing_kph is None:
        a.crossing_kph = a.speed_kph
    config.update({k:v for k,v in dict(cruise_kph=a.speed_kph,crossing_kph=a.crossing_kph,mode=a.mode,diagnostic_torque_rate_nm_s=a.diagnostic_torque_rate_nm_s).items() if v is not None})
    config=ShallowPressConfig(**config)
    if a.road_callback!='none' and config.diagnostic_torque_rate_nm_s is not None:
        p.error('road callback interface comparisons require the aligned torque capability')
    distance = a.approach_distance_m
    if config.fixed_reference:
        from ddevsim.strategies.shallow_press.fixed_speed import run_up_distance
        run_up = run_up_distance(config)
        if distance is None:
            distance = run_up
    elif distance is None:
        distance = DEFAULT_INITIAL_DISTANCE_M
    if a.duration_s is None:
        a.duration_s=60.
        if config.policy=='adaptive_speed':
            a.duration_s=min(180.,max(40.,12.+(distance+a.length_m+4.)/(config.crossing_kph/3.6)))
            if config.edge_speed_kph:
                # Never leave a fractional last integration interval.
                import math
                a.duration_s = math.ceil(max(a.duration_s, 18. + distance*3.6/config.crossing_kph
                                             + 3.6*(a.length_m+3.8)/config.edge_speed_kph))
    case=load_case(template,**dimensions,approach_distance_m=distance,stop_s=a.duration_s,fixed_origin=True)
    if config.fixed_reference:
        case = replace(case, geometry=replace(case.geometry,
                       road_run_out_m=max(case.geometry.road_run_out_m, run_up + 5.)))
    if a.tire_study:
        from ddevsim.scenarios.pit import validate_case
        edge=study.VARIANTS[a.tire_study].get('edge_transition_m',case.geometry.edge_transition_m)
        case=replace(case,geometry=replace(case.geometry,edge_transition_m=edge))
        validate_case(case,profile)
    supported=(a.engineering_profile=='e1' and priority and a.adaptive_speed and config.mode=='full'
               and a.tire_model=='mf52_research' and a.mf52_operating_mode==3114 and a.step_s==.0005
               and not any((a.probe,a.coast_contact_probe,a.model_diagnostic,a.contact_length_m,
                            config.flat_exit_brake,a.diagnostic_torque_rate_nm_s))
               and a.tyre_low_speed_m_s is None and a.road_callback=='none')
    if a.shallow_model=='tandem' and not supported:
        p.error('tandem requires full adaptive E1 with the unmodified MF52 3114 tire and 0.5 ms step')
    a.use_tandem = supported and a.shallow_model!='native'
    if a.hold_speed_kph is not None and not a.use_tandem:
        p.error('constant speed needs the R5 tandem E1 plant')
    if a.sampling_r7:
        from ddevsim.scenarios.sampling import expert_for, SPEED_BANDS, REVISION as scope_revision
        offset = a.center_y_m if a.case == 'wide' else (abs(a.center_y_m)-.63 if a.center_y_m is not None else 0.)
        geom = [a.length_m*100, width*100, a.depth_m*100, (offset or 0.)*100, a.approach_distance_m]
        if (any(abs(v-round(v))>1e-7 for v in geom)
            or expert_for(a.case, list(map(round,geom))) != 'shallow_press'):
            p.error('invalid R7 shallow scene')
        # Explicit physical-depth study. Keep legacy effective depth for tuning.
        lo,hi=SPEED_BANDS[round(a.depth_m*100)]
        if not lo <= a.hold_speed_kph <= hi:
            p.error('target outside R7 depth-specific speed band')
        a.speed_selection.update(study_scope=scope_revision,
                                 legacy_inside_depth_study=a.speed_selection.get("inside_depth_study"),
                                 inside_depth_study=lo <= a.hold_speed_kph <= hi)
    if a.use_tandem:
        from ddevsim.strategies.shallow_press.tandem.profile import tuning,recipe
        a.contact_recipe=recipe()
        if a.tire_study:
            a.contact_recipe.update(contact_revision='diagnostic_only',study=a.tire_study,
                                    geometry=asdict(study.geometry(a.tire_study)))
        a.lip_preview=asdict(tuning(a.case,a.depth_m))
        if a.hold_speed_kph is not None:
            from ddevsim.strategies.shallow_press.speed_hold import wide_step_weight
            step = wide_step_weight(a.depth_m,width)
            a.lip_preview['gain'] *= a.speed_selection.get('lip_gain_scale',1.)
            if a.speed_selection.get('exit_axle_bias'):
                a.lip_preview['front_timing'] = {
                    'peak_fraction': a.lip_preview['peak_fraction'] - a.speed_selection['front_lip_peak_shift'],
                    'lead_s': a.lip_preview['lead_s'] - a.speed_selection['front_lip_delay_s'],
                }
                a.speed_selection['controller_revision'] += '_axle4'
                from ddevsim.strategies.shallow_press import short_exit
                scale=short_exit.weight(a.length_m,width,a.depth_m,a.hold_speed_kph)
                if scale:
                    a.speed_selection['short_exit_scale']=scale
                    a.speed_selection['controller_revision'] += '_'+short_exit.REVISION
            if step:
                # Reserve torque slew before both tires climb the far lip.
                a.lip_preview['lead_s'] += .055*step
                a.lip_preview['gain'] *= 1.+.08*step
                a.speed_selection['controller_revision'] += '_wide1'
        if abs(round(a.duration_s/a.step_s)*a.step_s-a.duration_s)>1e-8:
            p.error('duration must align with the solver step')
    if a.dry_run:
        prepared=dict(strategy='shallow_press',route='PREVIEW_FEEDFORWARD_FEEDBACK',config=asdict(config),
            scene=asdict(case.geometry),tire_model=a.tire_model,road_callback=a.road_callback,
            body_feedback_delay_s=a.delay_s,motor_feedback_delay_s=a.motor_delay_s,
            vehicle_profile=profile.profile_id)
        if config.policy=='adaptive_speed':
            prepared['speed_selection']=a.speed_selection
        if a.use_tandem:
            prepared.update(contact_recipe=a.contact_recipe,lip_preview=a.lip_preview,
                            road_callback='tandem',engineering_profile=a.engineering_profile)
        if config.flat_exit_brake:
            prepared['auxiliary_native_brake'] = True
        if aligned:
            prepared.update(engineering_profile=a.engineering_profile, aligned_training_capture=not config.flat_exit_brake, vehicle_profile=profile.profile_id,
                            wheel_sequence=case.wheel_sequence,
                            static_reference='settled_1s_median_per_corner')
        print(json.dumps(prepared))
        return 0
    if a.claimed_output:
        run=ROOT/'runs/shallow_press'/a.case/a.run_id
        claim=json.loads((run/'run_claim.json').read_text(encoding='utf-8'))
        if (claim['output']!=str(run.resolve()) or claim['strategy_id']!='shallow_press' or
                claim['case_id']!=a.case or claim['run_id']!=a.run_id):raise ValueError('worker output claim mismatch')
        if set(f.name for f in run.iterdir())-{'run_claim.json','run_manifest.json','run.log'}:
            raise FileExistsError('claimed shallow output already used')
    else:run=claim_run(ROOT/'runs','shallow_press',a.case,a.run_id)
    try:return execute_run(a,config,case,run,capture)
    except Exception as exc:
        record=json.loads((run/'run_manifest.json').read_text(encoding='utf-8'))
        record.update(run_status='ERROR',task_status='ERROR',error=repr(exc),acceptance_pass=False)
        write_run_manifest(run,record)
        raise


def execute_run(a,config,case,run,capture):
    aligned = getattr(a, 'aligned_training_capture', False)
    profile = CENTERED_PAYLOAD_PROFILE if aligned or config.traction_priority else DEFAULT_PROFILE
    manifest=prepare_case(case,run,profile)
    if not a.probe:
        model=run/'model/run_all.par'
        model.write_text(release_constant_brake(model.read_text(encoding='utf-8')),encoding='utf-8')
        from ddevsim.vehicle_profiles.tuned_ii import vehicle_identity
        if vehicle_identity(model)!=manifest['vehicle']['vehicle_sha256']:
            raise ValueError('brake release unexpectedly changed vehicle hardware identity')
        manifest['procedure_brake_release_mpa']=0.
    aligned_capture = None
    if aligned:
        from ddevsim.strategies.shallow_press.aligned_capture import AlignedCapture, CHANNELS_SHA256, VEHICLE_SHA256
        # Validate the untouched parent before installing the distinct tire plant.
        aligned_capture = AlignedCapture(run/'model', manifest, case)
        manifest['aligned_training'] = dict(
            channels_sha256=CHANNELS_SHA256, base_vehicle_dynamics_sha256=VEHICLE_SHA256,
            tire_model=a.tire_model, same_dynamics_as_wheel_lift=False)
        if a.tire_model=='internal':
            manifest['aligned_training']['vehicle_dynamics_sha256'] = VEHICLE_SHA256
    if a.tire_model in ('mf52_compare','mf52_research'):
        from ddevsim.strategies.shallow_press.tire_comparison import make_mf52_tir,install_mf52_comparison,research_baseline_metadata,operating_mode_metadata
        model=run/'model/run_all.par';source=model.read_text(encoding='utf-8')
        tir,record=make_mf52_tir(source)
        if a.tire_study:
            tir,study_hash=study.tir_variant(tir,a.tire_study)
        (run/'model/tire_comparison.tir').write_text(tir,encoding='ascii')
        if a.tire_study:
            record.update(adopted=False,diagnostic_only=True,variation=study.VARIANTS[a.tire_study])
        elif a.tire_model=='mf52_research':record=research_baseline_metadata(record)
        record=operating_mode_metadata(record,a.mf52_operating_mode)
        stage=Path(tempfile.gettempdir())/'DDEV_tire_comparison'/hashlib.sha256(str(run).encode('utf-8')).hexdigest()[:16]
        stage.mkdir(parents=True,exist_ok=False);tire=stage/'tire_comparison.tir';tire.write_text(tir,encoding='ascii')
        from ddevsim.solver_api import parse_simfile
        program=parse_simfile(run/'model/simfile.sim')['PROGDIR'].rstrip('\\/')
        model.write_text(install_mf52_comparison(source,tire,program,a.mf52_operating_mode),encoding='utf-8')
        from ddevsim.vehicle_profiles.tuned_ii import vehicle_identity
        manifest['comparison_vehicle']={**record,'parent':case.vehicle_profile_id,
            'vehicle_sha256':vehicle_identity(model),'tire_sha256':sha256_file(tire),'ascii_stage':str(tire)}
    if a.contact_length_m or a.tyre_low_speed_m_s is not None:
        model=run/'model/run_all.par'
        text=contact_patch_comparison(model.read_text(encoding='utf-8'),a.contact_length_m)
        if a.tyre_low_speed_m_s is not None:text=low_speed_comparison(text,a.tyre_low_speed_m_s)
        model.write_text(text,encoding='utf-8')
        from ddevsim.vehicle_profiles.tuned_ii import vehicle_identity
        inherited={k:v for k,v in manifest.get('comparison_vehicle',{}).items() if k not in ('ascii_stage','vehicle_sha256')}
        manifest['comparison_vehicle']=dict(parent=case.vehicle_profile_id,underlying_tire=inherited,
            modification='EXPLICIT_TIRE_COMPARISON',length_m=a.contact_length_m,
            low_speed_m_s=a.tyre_low_speed_m_s,
            vehicle_sha256=vehicle_identity(model),adopted=False,diagnostic_only=True,
            adoption_scope='NOT_ADOPTED_CONTACT_CONFIGURATION_DIAGNOSTIC')
    if a.use_tandem:
        manifest['comparison_vehicle'].update(a.contact_recipe)
        if aligned:
            manifest['aligned_training']['contact_revision']=a.contact_recipe['contact_revision']
    if a.road_callback!='none':
        record=dict(manifest['comparison_vehicle'])
        for key in ('baseline_id','adoption_date','adoption_basis'):record.pop(key,None)
        record.update(adopted=False,diagnostic_only=True,adoption_scope='UNADOPTED_ROAD_CALLBACK_DIAGNOSTIC',
            baseline_parent_id='expert2_mf52_research_20261024',road_callback=a.road_callback,
            modification='EXTERNAL_ROAD_CALLBACK_'+a.road_callback.upper(),
            callback_contract='VS_STI_GET_ROAD_CONTACT_EXT_FUNC_Y_X_ID_Z_DY_DX_MUY_MUX',
            isotropic_friction_only=True,physical_road_geometry_changed=False)
        manifest['comparison_vehicle']=record
    if config.flat_exit_brake:
        from ddevsim.strategies.shallow_press.native import install_flat_exit_brakes
        manifest['import_names'] = install_flat_exit_brakes(run/'model', manifest['import_names'])
        manifest['auxiliary_native_brake'] = dict(active=True, pressure_unit='MPa',
                                                  legacy_training_compatible=False)
    capture_training = aligned_capture if not (config.flat_exit_brake or a.tire_study) else None
    # Additional telemetry changes no physical vehicle parameter.
    model=run/'model/run_all.par'; text=model.read_text(encoding='utf-8')
    extra=[root+w for root in ('My_Bk_','My_WC_') for w in ('L1','R1','L2','R2')]
    if a.use_tandem:
        extra.extend(k+'_'+w for k in ('Yaw','Roll') for w in ('L1','R1','L2','R2')
                     if k+'_'+w not in manifest['export_names'])
    text=text.replace('\nEND\n','\n'+''.join('EXPORT '+n+'\n' for n in extra)+'END\n')
    if any(('EXPORT '+n+'\n') not in text for n in extra):raise ValueError('telemetry insertion failed')
    model.write_text(text,encoding='utf-8'); manifest['export_names']+=extra
    sim=run/'model/simfile.sim'; text=sim.read_text(encoding='utf-8')
    text=re.sub(r'(?m)^PORTS_EXP \d+$','PORTS_EXP '+str(len(manifest['export_names'])),text)
    text=text.replace('contact_mpc_stationary_probe','shallow_preview')
    sim.write_text(text,encoding='utf-8')
    if a.step_s!=.0005:
        path=run/'model/run_all.par'; txt=path.read_text(encoding='utf-8')
        txt,n=re.subn(r'(?m)^tstep\s+[-+0-9.eE]+$','tstep '+str(a.step_s),txt)
        if n!=1:raise ValueError('native step declaration missing')
        path.write_text(txt,encoding='utf-8')
    if config.policy=='adaptive_speed':
        from ddevsim.strategies.shallow_press.adaptive_speed import AdaptiveSpeedStrategy
        if a.use_tandem:
            from ddevsim.strategies.shallow_press.lip_preview import PreviewStrategy
            if a.hold_speed_kph is not None:
                from ddevsim.strategies.shallow_press.speed_hold import SpeedHoldStrategy
                strategy=SpeedHoldStrategy(a.lip_preview)
            else:
                strategy=PreviewStrategy(a.lip_preview)
        else:
            strategy=AdaptiveSpeedStrategy()
    elif config.policy == 'fixed_speed':
        from ddevsim.strategies.shallow_press.fixed_speed import FixedSpeedStrategy
        strategy = FixedSpeedStrategy()
    elif config.policy=='event_crawl':
        from ddevsim.strategies.shallow_press.event_controller import EventCrawlStrategy
        strategy=EventCrawlStrategy()
    else:strategy=ShallowPressStrategy()
    strategy.reset(StrategyContext('shallow_press',case.vehicle_profile_id,a.case,.02,
        dict(scenario=asdict(case.geometry),controller=asdict(config)),{}))
    bridge=NativePreviewBridge(strategy,manifest['export_names'],step_s=a.step_s,delay_s=a.delay_s,motor_delay_s=a.motor_delay_s)
    (run/'control_config.json').write_text(json.dumps(asdict(config),indent=2)+'\n',encoding='utf-8')
    engineering = None
    if getattr(a, 'engineering_profile', None):
        from ddevsim.vehicle_profiles.engineering import Engineering
        if config.flat_exit_brake:
            raise ValueError('engineering uses only the nine standard inputs')
        bridge.actuation.edge_damping = True
        if a.use_tandem and a.hold_speed_kph is not None:
            bridge.actuation.short_exit_scale = a.speed_selection.get('short_exit_scale',0.)
        bridge.actuation.passive_reference = a.passive_suspension
        if capture_training is not None:
            from ddevsim.dynamics_data.request_trace import RecordingEngineering as Engineering
        engineering = Engineering(bridge, manifest['export_names'], run/'model', a.engineering_profile)
    sources=[Path(__file__).resolve()]+[ROOT/'src/ddevsim/strategies/shallow_press'/n for n in
        ('preview.py','config.py','controller.py','traction.py','native.py','actuation.py','assessment.py','tire_comparison.py','body_control.py','contact_kinematics.py','suspension_geometry.py','fast_load.py',
         'event_config.py','event_phases.py','event_speed.py','event_controller.py','event_assessment.py','road_callback.py')]
    if a.hold_speed_kph is not None:
        sources.append(ROOT/'src/ddevsim/strategies/shallow_press/short_exit.py')
        sources.append(ROOT/'src/ddevsim/strategies/shallow_press/speed_hold.py')
    if config.fixed_reference:
        sources.append(ROOT/'src/ddevsim/strategies/shallow_press/fixed_speed.py')
    if config.policy=='adaptive_speed':
        sources.append(ROOT/'src/ddevsim/strategies/shallow_press/adaptive_speed.py')
    if aligned:
        sources += [ROOT/'src/ddevsim'/n for n in ('strategies/shallow_press/aligned_capture.py',
                    'dynamics_data/lift_training.py')]
    sources += [ROOT/'src/ddevsim'/n for n in ('units.py','cosim.py','chassis_contact.py')]
    sources += [ROOT/'src/ddevsim'/n for n in ('solver_api.py','pothole_case.py','vehicle_case.py','visual_mesh.py',
        'scenarios/pit.py','scenarios/builder.py','scenarios/parameters.py','vehicle_profiles/tuned_ii.py',
        'vehicle_profiles/transformations.py','runtime/contracts.py','runtime/run_workspace.py')]
    if engineering:
        sources += [ROOT/'src/ddevsim/vehicle_profiles'/n for n in ('engineering.py','mf52.py')]
    if a.use_tandem:
        folder=ROOT/'src/ddevsim/strategies/shallow_press'
        sources.extend([folder/'lip_preview.py',*sorted((folder/'tandem').glob('*.py'))])
        sources.extend(sorted((ROOT/'src/ddevsim/vehicle_profiles/tandem').glob('*.py')))
        manifest['lip_preview']=a.lip_preview
    code={str(f.relative_to(ROOT)):sha256_file(f) for f in sources}
    for f in sources:
        dest=run/'source'/f.relative_to(ROOT); dest.parent.mkdir(parents=True,exist_ok=True); dest.write_bytes(f.read_bytes())
    manifest.update(run_status='RUNNING',task_status='UNASSESSED',route='PREVIEW_FEEDFORWARD_FEEDBACK',
        effective_config=asdict(config),capability=config.capability_metadata(),diagnostic_options={**vars(a),'config':str(a.config) if a.config else None,
            'demonstration_config':str(a.demonstration_config) if a.demonstration_config else None},
        source_sha256=code,final_model_sha256=sha256_file(run/'model/run_all.par'))
    plant=freeze_run_inputs(run,manifest)
    write_run_manifest(run,manifest)
    def probe(t,exports):
        u=[0.]*9
        for i in range(4):
            begin=4+5*i
            if begin<=t<begin+1:u[4+i]=400
            if begin+2<=t<begin+3:u[4+i]=-400
        return u
    coast_started=[None]
    callback_road=None
    if a.road_callback!='none' or a.use_tandem:
        from ddevsim.strategies.shallow_press.road_callback import CallbackRoad
        from ddevsim.solver_api import parse_simfile
        libraries=set(re.findall(r'(?m)^EXTERNAL_TIRE_MODULE_DLL (.+)$',(run/'model/run_all.par').read_text(encoding='utf-8')))
        if len(libraries)!=1:raise ValueError('one external tire wrapper required')
        args=(manifest['export_names'],asdict(case.geometry),
              Path(parse_simfile(run/'model/simfile.sim')['DLLFILE']),Path(next(iter(libraries)).strip()))
        if a.use_tandem:
            from ddevsim.vehicle_profiles.tandem.interface import TandemRoad
            opts={'params':study.geometry(a.tire_study)} if a.tire_study else {}
            callback_road=TandemRoad(*args,model.read_text(encoding='utf-8'),**opts)
        else:
            callback_road=CallbackRoad(*args,a.road_callback)
    def command(t,exports):
        if callback_road is not None:
            callback_road.update(t,exports);callback_road.install()
        if a.coast_contact_probe:
            front=max(exports[manifest['export_names'].index('X_'+w)] for w in ('L1','R1'))
            if coast_started[0] is None and front>case.geometry.start_station_m-.5:
                coast_started[0]=t
            if coast_started[0] is not None:return (0.,)*9
        action = (engineering or bridge)(t,exports)
        if engineering and bridge.rows and abs(bridge.rows[-1]['command_end_s']-t) < 1e-8:
            for name, value in zip(manifest['import_names'], action):
                bridge.rows[-1]['imp_'+name] = value
        if capture_training is not None:
            capture_training.update_label(strategy)
        return action
    dynamics=None
    if a.dynamics_episode_id:
        from ddevsim.dynamics_data.expert_capture import ExpertCapture
        dynamics=ExpertCapture(manifest['import_names'],manifest['export_names'],
                               native_log_period_s=.001,max_duration_s=a.duration_s,
                               keep_assessment_log=True)
    try:
        native=run_stepwise(run/'model/simfile.sim',probe if a.probe else command,
            None if dynamics else run/'native_1ms.csv',
            manifest['import_names'],manifest['export_names'],log_decimation=round(.001/a.step_s),
            transition_sink=(capture_training.on_transition if capture_training else
                             dynamics.on_transition if dynamics else None),
            transition_every_step=capture_training is not None,
            log_sink=dynamics.on_log if dynamics else None,
            demonstration_dir=(run/'demonstration') if capture and capture['enabled'] else None)
        if native['error_message'] or not native['reached_configured_stop']:raise RuntimeError(str(native))
        if a.probe: result=dict(status='PROBE_ONLY',simulation_pass=False,acceptance_pass=False)
        else:
            values=dynamics.structured_log() if dynamics else read_native_log(run/'native_1ms.csv')
            if config.traction_priority:
                from ddevsim.strategies.shallow_press.event_assessment import assess_traction_priority
                result = assess_traction_priority(values, asdict(case.geometry), strategy.summary(),
                                                   config, strategy.records, case_id=a.case)
                if a.hold_speed_kph is not None:
                    from ddevsim.strategies.shallow_press.speed_hold import assess_hold
                    assess_hold(result, values, asdict(case.geometry), config, strategy.records)
            elif config.fixed_reference:
                from ddevsim.strategies.shallow_press.event_assessment import assess_fixed_speed
                result = assess_fixed_speed(values, asdict(case.geometry), strategy.summary(),
                                            config, strategy.records, case_id=a.case)
            elif config.policy=='event_crawl':
                from ddevsim.strategies.shallow_press.event_assessment import assess_event
                result=assess_event(values,asdict(case.geometry),strategy.summary(),config,strategy.records,case_id=a.case)
            else:result=assess(values,asdict(case.geometry),strategy.summary(),config.settle_s,config.crossing_kph)
            if config.diagnostic_torque_rate_nm_s is not None:
                result=capability_diagnostic(result,values,config.actuation_torque_rate_nm_s)
            if dynamics is None:
                with (run/'control_intervals.csv').open('x',newline='',encoding='utf-8') as f:
                    w=csv.DictWriter(f,fieldnames=list(bridge.rows[0])); w.writeheader(); w.writerows(bridge.rows)
            (run/'control_diagnostics.json').write_text(json.dumps(strategy.records,indent=2,allow_nan=False)+'\n',encoding='utf-8')
            if config.policy!='legacy':
                digest=sha256_file(run/'control_diagnostics.json')
                result['control_diagnostics_sha256']=digest;manifest['control_diagnostics_sha256']=digest
            if a.coast_contact_probe:
                result.update(status='CONTACT_COAST_PROBE_ONLY',simulation_pass=False,
                              coast_started_s=coast_started[0],acceptance_pass=False)
        if callback_road is not None:
            callback_record=callback_road.write(run);result['contact_callback']=callback_record
            result['criteria']['contact_callback_interface']=callback_record['interface_valid']
            result['simulation_pass']=result['simulation_pass'] and callback_record['interface_valid']
            manifest['contact_callback']=callback_record
            if a.use_tandem:
                result['lip_preview']=a.lip_preview
                if not callback_record['interface_valid']:
                    result.update(status='FAIL',simulation_pass=False)
        if a.model_diagnostic or a.mf52_operating_mode!=3114 or a.contact_length_m or a.tyre_low_speed_m_s is not None or a.road_callback!='none':
            result=model_diagnostic_result(result)
        result.update(strategy_id='shallow_press',native=native,scene=asdict(case.geometry),config=asdict(config),
            plant=plant,capability=config.capability_metadata(),input_provenance_sha256=manifest['input_provenance_sha256'],
            native_csv_sha256=None if dynamics else sha256_file(run/'native_1ms.csv'),
            model_sha256=manifest['final_model_sha256'])
        if config.policy=='adaptive_speed':
            from ddevsim.strategies.shallow_press.adaptive_speed import training_candidate
            if engineering:
                data = (study.diagnostic_report(engineering,a.tire_study,tire,study_hash)
                        if a.tire_study else engineering.finish())
                manifest['engineering'] = result['engineering'] = data
                if aligned_capture:
                    manifest['aligned_training']['engineering'] = data
                    manifest['aligned_training']['same_dynamics_as_wheel_lift'] = data['profile']=='e1' and a.use_tandem
                    manifest['aligned_training']['same_actuators_as_wheel_lift'] = data['profile']=='e1'
                result['criteria']['engineering'] = data['passed']
                if not data['passed']:
                    result.update(status='FAIL', simulation_pass=False)
            result['speed_selection']=a.speed_selection
            result['expert_training']=training_candidate(result, aligned_plant=aligned_capture is not None)
            if a.tire_study:
                result['scope']='TIRE_SENSITIVITY_ONLY'
                result['expert_training']['eligible']=False
                result['expert_training']['checks']['production_plant']=False
            if a.passive_suspension:
                result['scope'] = 'PASSIVE_SUSPENSION_COMPARISON_ONLY'
                result['expert_training']['eligible'] = False
                result['expert_training']['checks']['active_suspension'] = False
            if config.flat_exit_brake:
                result['expert_training']['eligible'] = False
                result['expert_training']['checks']['legacy_action_layout'] = False
                result['auxiliary_native_brake'] = manifest['auxiliary_native_brake']
            manifest['expert_training']=result['expert_training']
        if aligned_capture is not None:
            result['aligned_training'] = manifest['aligned_training']
            result['centered_static_reference'] = strategy.summary().get('centered_static_reference')
            if capture_training is not None:
                result['training_capture'] = capture_training.write(run, result)
                manifest['training_capture'] = result['training_capture']
                manifest['training_npz_sha256'] = sha256_file(run/'training.npz')
                manifest['training_json_sha256'] = sha256_file(run/'training.json')
        if dynamics is not None and (config.policy!='adaptive_speed' or result['expert_training']['eligible']):
            result['dynamics_episode']=dynamics.send(a.dynamics_episode_id,
                scenario_id='S1_shallow_press',scenario_parameters=asdict(case.geometry),
                vehicle_model=run/'model/run_all.par',expert_strategy='shallow_press',
                native_result=native,strategy_result=result,random_seed=None)
            from ddevsim.dynamics_data.expert_capture import prune_native_output
            result['native_temp_pruned_files']=prune_native_output(run)
        elif dynamics is not None:
            result['dynamics_episode']={'status':'SKIPPED_EXPERT_SCREEN'}
        (run/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8')
        manifest.update(run_status='COMPLETED',task_status=result['status'],acceptance_pass=False,
            simulation_pass=result['simulation_pass'],result_sha256=sha256_file(run/'result.json'))
    except Exception as exc:
        manifest.update(run_status='ERROR',task_status='ERROR',error=str(exc),acceptance_pass=False)
        raise
    finally:write_run_manifest(run,manifest)
    if capture and capture['enabled']:
        from ddevsim.demonstration.capture import capture_episode
        try:
            collection=capture_episode(run,capture)
            manifest['demonstration']=dict(status=collection['collection_status'],trainable=False,
                episode='demonstration/episode/episode.json')
        except Exception as exc:
            manifest['demonstration']=dict(status='ERROR',trainable=False,error=repr(exc))
        write_run_manifest(run,manifest)
    print(json.dumps(dict(run=str(run),status=result['status'],diagnostic_motion_pass=result.get('diagnostic_motion_pass'),metrics=result.get('metrics'),criteria=result.get('criteria'))))
    return 0


if __name__=='__main__':raise SystemExit(main())
