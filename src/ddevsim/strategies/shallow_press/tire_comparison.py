"""Independent MF-Tyre 5.2 comparison; never mutates the shared vehicle.

Sources: installed Tire Models (Dec2018) pp58,66; MF-Tyre/MF-Swift6.2
manual pp34-35 (FITTYP6),39-46 (property-file coefficient groups).
Coefficient transfer does not establish tire/vehicle equivalence or validation.
"""
from ddevsim.vehicle_profiles.mf52 import make_mf52_tir, install_mf52_comparison


def research_baseline_metadata(record):
    """User adoption on2026-10-24 is scoped to expert-two research only.

    Coefficients and assumptions remain exactly those of the comparison;
    adoption neither establishes physical equivalence nor real safety.
    """
    return dict(record,adopted=True,baseline_id='expert2_mf52_research_20261024',
        adoption_scope='EXPERT2_RESEARCH_ONLY',adoption_date='2026-10-24',
        adoption_basis='USER_SELECTED_AFTER_22_CASE_COMPARISON',
        real_vehicle_validated=False)


def operating_mode_metadata(record,mode):
    if mode not in (3104,3114,3124,3534,3544):raise ValueError('unsupported tire mode diagnostic')
    if mode==3114:return dict(record)
    updated={k:v for k,v in record.items() if k not in ('baseline_id','adoption_date','adoption_basis')}
    updated.update(adopted=False,adoption_scope='NOT_ADOPTED_MODEL_DIAGNOSTIC',
        baseline_parent_id='expert2_mf52_research_20261024',operating_mode=mode,
        comparison_id='mf52_mode_'+str(mode),diagnostic_only=True,
        parameter_status='SAME_TIR_WITH_UNVALIDATED_MODE_SPECIFIC_DEFAULTS',
        manual_basis='Installed MFTyre-MFSwift_Help.pdf pp24-29; contact B=5 needs MF-Swift',
        assumptions=list(record.get('assumptions',[]))+['Operating switch explicitly overridden to'+str(mode)+
            '; transient/enveloping parameters and belt mass/inertia allocation are not calibrated'])
    return updated
