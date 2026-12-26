"""TruckSim 2019 model 8 installation shared by both experts."""
import hashlib
import math
import re
import tempfile
from pathlib import Path

TIRE_SHA256 = "a2b317f2a2f06bc58c2c518814ee3ac1b6f39aadb31bef1a5c734c4f6eb444fa"


def make_mf52_tir(source):
    blocks=re.findall(r'BEGIN_PACEJKA_52_DATA\n(.*?)END_PACEJKA_52_DATA',source,re.S)
    if len(blocks)!=4 or len(set(blocks))!=1:raise ValueError('four identical legacy tires required')
    data={k:float(v) for k,v in re.findall(r'P52_(\w+)\s+([-+0-9.eE]+)',blocks[0])}
    sections={
        'MODEL':{'FITTYP':6,'TYRESIDE':"'Left'",'LONGVL':data['LONGVL'],'VXLOW':.2,
                 'ROAD_INCREMENT':.01,'ROAD_DIRECTION':1},
        'DIMENSION':{'UNLOADED_RADIUS':data['R0'],'WIDTH':.175,'RIM_RADIUS':.1651,
                     'RIM_WIDTH':.127,'ASPECT_RATIO':.70},
        'OPERATING_CONDITIONS':{'INFLPRES':220000,'NOMPRES':220000},
        'INERTIA':{'MASS':9.3,'IXX':.4,'IYY':.4,'BELT_MASS':data['MBELT'],'GRAVITY':-9.81},
        'VERTICAL':{'FNOMIN':data['FZ0'],'VERTICAL_STIFFNESS':220000,'VERTICAL_DAMPING':0,
                    'BREFF':0,'DREFF':0,'FREFF':0,'Q_RE0':1,'Q_V1':0,'Q_FZ2':0},
        'SCALING_COEFFICIENTS':{},'LONGITUDINAL_COEFFICIENTS':{},'LATERAL_COEFFICIENTS':{},
        'ALIGNING_COEFFICIENTS':{},'OVERTURNING_COEFFICIENTS':{},'ROLLING_COEFFICIENTS':{}}
    special={'R0','FZ0','LONGVL','MBELT','MU_REF_X','MU_REF_Y'}
    for key,value in data.items():
        if key in special:continue
        mapped='LFZO' if key=='LFZ0' else key
        if key.startswith('L'):group='SCALING_COEFFICIENTS'
        elif key.startswith('QSX'):group='OVERTURNING_COEFFICIENTS'
        elif key.startswith('QSY'):group='ROLLING_COEFFICIENTS'
        elif key.startswith(('Q','SSZ')):group='ALIGNING_COEFFICIENTS'
        elif key.startswith(('P','R')) and 'X' in key:group='LONGITUDINAL_COEFFICIENTS'
        elif key.startswith(('P','R')) and 'Y' in key:group='LATERAL_COEFFICIENTS'
        else:raise ValueError('unmapped MF52 coefficient '+key)
        sections[group][mapped]=value
    lines=['! Research comparison, copied MF52 coefficients; NOT a calibrated tire.',
           "[UNITS]","LENGTH = 'meter'","FORCE = 'newton'","ANGLE = 'radians'","MASS = 'kg'","TIME = 'second'"]
    for section,values in sections.items():
        lines.append('['+section+']')
        lines.extend(k+' = '+(v if isinstance(v,str) else format(v,'.10g')) for k,v in values.items())
    return '\n'.join(lines)+'\n',dict(modification='MF_TYRE_52_EXTERNAL_COMPARISON',adopted=False,
        is_same_vehicle_identity=False,source_coefficient_count=len(data),
        coefficient_mapping='P52_ prefix removed; LFZ0 -> LFZO; special geometry/load fields mapped',
        assumptions=['175/70R13 rim width127mm and mass9.3kg are unverified tire-file metadata',
                     'External rigid tire inertia overridden to original IT=.4; native IW=.9 retained',
                     'Linear vertical stiffness220000N/m; no added vertical damping; constant nominal RRE',
                     'VXLOW=.2m/s; dynamics switch3114 (smooth road, linear transient, symmetric combined)'],
        omitted_internal_scalars={k:data[k] for k in ('MU_REF_X','MU_REF_Y')})


def install_mf52_comparison(source,tir_path,program_dir,operating_mode=3114):
    """Native model8 replaces native model7 including its shear installation."""
    if not str(tir_path).isascii():raise ValueError('external tire requires ASCII path')
    if operating_mode not in (3104,3114,3124,3534,3544):raise ValueError('unsupported tire mode diagnostic')
    program=str(program_dir).replace('/','\\')
    install=('OPT_TIRE_INERTIA_EXTERNAL 1\n'
             'EXTERNAL_TIRE_MODULE_DLL '+program+'\\Resources\\Extensions\\External_Tire_API\\win64\\DelftTyreWrapper.dll\n'
             'INSTALL_EXTERNAL_TIRE_API\nDELFT_TYRE_DATA '+str(tir_path).replace('/','\\')+'\n'
             'DELFT_TYRE_DLL '+program+'\\Resources\\Extensions\\TNO_DelftTyre\\win64\\tno_delfttyre.dll\n'
             'DELFT_TYRE_SW '+str(operating_mode)+'\nDELFT_TYRE_INIT')
    source,count=re.subn(r'INSTALL_TIRE_PAC52[^\n]*\nBEGIN_PACEJKA_52_DATA\n.*?END_PACEJKA_52_DATA',lambda _:install,source,flags=re.S)
    if count!=4:raise ValueError('expected four MF52 installations')
    source,count=re.subn(r'(?m)^OPT_TIRE_MODEL 7$','OPT_TIRE_MODEL 8',source)
    if count!=4:raise ValueError('expected four built-in MF52 tires')
    return source


def release_constant_brake(text):
    pattern=r'(ENTER_PARSFILE Procedures\\[^\n]+\n)(.*?)(EXIT_PARSFILE Procedures\\[^\n]+)'
    def modify(match):
        body,count=re.subn(r'(?m)^PBK_CON_CONSTANT[ \t]+1[ \t]*$','PBK_CON_CONSTANT 0',match.group(2))
        if count!=1:raise ValueError('expected one inherited constant brake')
        return match.group(1)+body+match.group(3)
    amended,count=re.subn(pattern,modify,text,flags=re.S)
    if count!=1:raise ValueError('expected one independent procedure')
    return amended


def configure_dynamic_plant(model, import_names):
    from ddevsim.solver_api import parse_simfile

    par = model / "run_all.par"
    source = release_constant_brake(par.read_text(encoding="utf-8"))
    tir, _ = make_mf52_tir(source)
    local = model / "tire_comparison.tir"
    local.write_bytes(tir.replace("\n", "\r\n").encode("ascii"))
    digest = hashlib.sha256(local.read_bytes()).hexdigest()
    if digest != TIRE_SHA256:
        raise ValueError("MF52 coefficient file differs from deployment")
    stage = Path(tempfile.gettempdir()) / "DDEV_tire_comparison" / digest[:24]
    stage.mkdir(parents=True, exist_ok=True)
    tire = stage / local.name
    if not tire.exists():
        # Concurrent workers must never read a partial coefficient file.
        with tempfile.NamedTemporaryFile(dir=stage, delete=False) as stream:
            stream.write(local.read_bytes())
        pending = Path(stream.name)
        try:
            pending.rename(tire)
        except FileExistsError:
            pending.unlink()
    if tire.read_bytes() != local.read_bytes():
        raise ValueError("staged tire differs from approved MF52")
    program = parse_simfile(model / "simfile.sim")["PROGDIR"].rstrip("\\/")
    text = install_mf52_comparison(source, tire, program)
    if (re.findall(r"(?m)^PBK_CON\S* .*", text) != ["PBK_CON_CONSTANT 0"]
            or re.findall(r"(?m)^OPT_SC .*", text) != ["OPT_SC 0"]
            or re.findall(r"(?m)^IMPORT (\S+)", text) != list(import_names)
            or len(import_names) != 9 or text.count("DELFT_TYRE_SW 3114") != 4):
        raise ValueError("unexpected brake, driver, tire or input configuration")
    par.write_text(text, encoding="utf-8")
    return dict(tire_sha256=digest, mode=3114, pressure_mpa=0., tire_path=str(tire))


def verify_dynamic_plant(model, record):
    """Verify TruckSim's own output, independent of the requested configuration."""
    return _verify_tire_echo(model,record,TIRE_SHA256)


def _verify_tire_echo(model,record,expected_sha):
    echo, = (model / "output").glob("*_echo.par")
    text = echo.read_text(encoding="latin1")
    tires = re.findall(r"(?m)^DELFT_TYRE_DATA[ \t]+(.+?)\s*$", text)
    if (re.findall(r"(?m)^PBK_CON_CONSTANT\s+(\S+)", text) != ["0"]
            or re.findall(r"(?m)^PBK_CON_OFFSET\s+(\S+)", text) != ["0"]
            or re.findall(r"(?m)^OPT_SC\s+(\S+)", text) != ["0"]
            or re.findall(r"(?m)^OPT_TIRE_MODEL\([^)]+\)\s+(\S+)", text) != ["8"] * 4
            or re.findall(r"(?m)^DELFT_TYRE_SW\s+(\S+)", text) != ["3114"] * 4
            or tires != [record["tire_path"]] * 4
            or hashlib.sha256(Path(record["tire_path"]).read_bytes()).hexdigest() != expected_sha
            or len(re.findall(r"(?im)^DELFT_TYRE_DLL +.*tno_delfttyre[.]dll", text)) != 4):
        raise ValueError("TruckSim echo does not confirm the zero-brake MF52 plant")
    return dict(record, echo_verified=True, echo_sha256=hashlib.sha256(echo.read_bytes()).hexdigest(),
                par_sha256=hashlib.sha256((model / "run_all.par").read_bytes()).hexdigest())


class NativeActuation:
    """Enforce the shared software envelope on every solver input, in native units."""
    caps = (500.,) * 4 + (18200.,) * 4 + (220.,)
    rates = (1000.,) * 4 + (45400.,) * 4 + (400.,)

    def __init__(self, controller):
        self.controller = controller
        self.last = (0.,) * 9
        self.time = None

    def __call__(self, time, state):
        requested = self.controller(time, state)
        dt = .0005 if self.time is None else time - self.time
        if not 0 < dt <= .00050001 or len(requested) != 9 or not all(map(math.isfinite, requested)):
            raise ValueError("unexpected native actuation step")
        self.time = time
        self.last = tuple(min(cap, prev + rate * dt, max(-cap, prev - rate * dt, value))
                          for value, prev, cap, rate in zip(requested, self.last, self.caps, self.rates))
        return self.last
