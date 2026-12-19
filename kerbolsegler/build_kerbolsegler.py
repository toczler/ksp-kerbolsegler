"""Generate the Kerbolsegler craft (solar orbiter) from installed part definitions.

Based on build_munfalke.py from github.com/toczler/ksp-munfalke: same parser,
part templates and launcher; a small probe on the Dunabussard transfer stage. Saved part states
are reused from the stock craft bundled with the game.

    python -m kerbolsegler.build_kerbolsegler --ksp "<KSP folder>"
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Default Steam location on Windows; override with --ksp or the KSP_DIR variable.
KSP = Path(os.environ.get("KSP_DIR", r"C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program"))


@dataclass
class Node:
    name: str
    values: list = field(default_factory=list)
    children: list = field(default_factory=list)

    def get(self, key, default=None):
        return next((v for k, v in self.values if k == key), default)

    def set(self, key, value):
        self.values = [(k, v) for k, v in self.values if k != key]
        self.values.append((key, str(value)))

    def nodes(self, name):
        return [n for n in self.children if n.name == name]

    def render(self, depth=0):
        indent = '\t' * depth
        lines = [] if self.name == 'ROOT' else [indent + self.name, indent + '{']
        d = depth if self.name == 'ROOT' else depth + 1
        lines += ['\t' * d + k + ' = ' + v for k, v in self.values]
        for child in self.children:
            lines.extend(child.render(d))
        if self.name != 'ROOT':
            lines.append(indent + '}')
        return lines


def parse(text):
    root = Node('ROOT')
    stack = [root]
    pending = None
    for line in text.splitlines():
        line = line.split('//', 1)[0].strip()
        for token in re.split(r'([{}])', line):
            token = token.strip()
            if not token:
                continue
            if token == '{':
                if pending is None:
                    raise ValueError('Unnamed node')
                n = Node(pending)
                stack[-1].children.append(n)
                stack.append(n)
                pending = None
            elif token == '}':
                stack.pop()
            elif '=' in token:
                k, v = token.split('=', 1)
                stack[-1].values.append((k.strip(), v.strip()))
            else:
                pending = token
    if len(stack) != 1:
        raise ValueError('Unbalanced braces')
    return root


def vector(text):
    return tuple(float(v.strip()) for v in text.split(',')[:3])


def fmt(v):
    return ','.join(f'{x:.9g}' for x in v)


def qmul(a, b):
    x,y,z,w = a
    X,Y,Z,W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def rotate(q, v):
    return qmul(qmul(q, (*v, 0)), (-q[0],-q[1],-q[2],q[3]))[:3]


def main(ksp_dir=None):
    ksp = Path(ksp_dir) if ksp_dir else KSP
    configs = {}
    for folder in ['Squad']:
        for path in (ksp / 'GameData' / folder).rglob('*.cfg'):
            try:
                tree = parse(path.read_text(encoding='utf-8-sig', errors='replace'))
            except (ValueError, IndexError):
                continue
            for node in tree.nodes('PART'):
                if node.get('name'):
                    configs[node.get('name').replace('_', '.')] = node

    templates = {}
    # Only bundled stock craft supply saved part states; no downloaded designs.
    for filename in ['Kerbal X.craft', 'ToTheMun.craft', 'AeroEquus.craft',
                     'GDLV3.craft', 'ComSat Lx.craft', 'Science Jr.craft']:
        for n in parse((ksp/'Ships/VAB'/filename).read_text(encoding='utf-8-sig', errors='replace')).nodes('PART'):
            key = n.get('part').rsplit('_', 1)[0]
            templates.setdefault(key, n)

    parts = []
    info = []
    identity = (0, 0, 0, 1)

    def add(key, pos, stage=-1, group='orbiter', quat=identity):
        cfg = configs[key]
        template = templates.get(key)
        n = Node('PART')
        if template:
            n.children = copy.deepcopy(template.children)
            n.children = [c for c in n.children if c.name in ('MODULE','RESOURCE','EVENTS','ACTIONS','PARTDATA')]
            cfgmods = {m.get('name') for m in cfg.nodes('MODULE')}
            n.children = [c for c in n.children if c.name != 'MODULE' or c.get('name') in cfgmods]
        else:
            n.children = [Node('EVENTS'), Node('ACTIONS')]
            for module in cfg.nodes('MODULE'):
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
            n.children += copy.deepcopy(cfg.nodes('RESOURCE'))
        # Older bundled craft omit newer modules such as the Terrier variants.
        saved_modules = {m.get('name') for m in n.nodes('MODULE')}
        for module in cfg.nodes('MODULE'):
            if module.get('name') not in saved_modules:
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
        ident = 2612060000 + len(parts)
        attrs = dict(part=f'{key}_{ident}', partName='Part', persistentId=ident,
                     pos=fmt(pos), attPos='0,0,0', attPos0=fmt(pos), rot=fmt(quat),
                     attRot=fmt(quat), attRot0=fmt(quat), mir='1,1,1', symMethod='Radial',
                     autostrutMode='Grandparent', rigidAttachment='False', istg=stage,
                     resPri=0, dstg=max(stage,0), sidx=-1, sqor=-1, sepI=-1,
                     attm=0, sameVesselCollision='False', modCost=0, modMass=0, modSize='0,0,0')
        for k,v in attrs.items(): n.set(k,v)
        # Reset saved action bindings, IDs, fuel depletion, and active state.
        def reset(node):
            for k,v in list(node.values):
                if k == 'actionGroup': node.set(k, 'None')
                if k == 'flagURL': node.set(k, 'Squad/Flags/default')
                if k == 'persistentId': node.set(k, '0')
            for child in node.children: reset(child)
        for child in n.children: reset(child)
        for module in n.nodes('MODULE'):
            name = module.get('name')
            if name in ('ModuleEngines','ModuleEnginesFX'):
                for k,v in dict(EngineIgnited='False', engineShutdown='False',
                                stagingEnabled='True', thrustPercentage=100).items(): module.set(k,v)
            if name == 'ModuleAnchoredDecoupler':
                module.set('isDecoupled', 'False')
                module.set('stagingEnabled', 'True')
                module.set('ejectionForcePercent', 100)
            if name == 'ModuleDecouple':
                module.set('isDecoupled','False')
                module.set('stagingEnabled', 'False' if key == 'HeatShield1' else 'True')
            if name == 'ModuleCommand':
                module.set('hibernateOnWarp', 'True')   # saves power during long warps
            if name == 'ModuleParachute':
                module.set('deploymentState','STOWED')
                module.set('stagingEnabled','True')
                module.set('deployAltitude',1000)
                module.set('minAirPressureToOpen',0.01)
            if name == 'ModulePartVariants':
                variant_cfg = next(m for m in cfg.nodes('MODULE') if m.get('name') == name)
                variants = variant_cfg.nodes('VARIANT')
                variant = variant_cfg.get('baseVariant', variants[0].get('name') if variants else '')
                if key == 'engineLargeSkipper.v2': variant = 'Shroud'
                module.set('selectedVariant', variant)
            if name == 'ModuleWheelDeployment':
                module.set('position',0)
                module.set('stateString','Retracted')
                module.set('deployTarget',0)
                for action in module.nodes('ACTIONS'):
                    for a in action.children:
                        if a.name in ('ActionToggle','ToggleAction'):
                            a.set('actionGroup','Gear')
        resource_cfg = {r.get('name'):r for r in cfg.nodes('RESOURCE')}
        for resource in n.nodes('RESOURCE'):
            if resource.get('name') in resource_cfg:
                rc = resource_cfg[resource.get('name')]
                resource.set('amount',rc.get('amount'))
                resource.set('maxAmount',rc.get('maxAmount'))
        parts.append(n)
        info.append(dict(key=key, cfg=cfg, pos=pos, quat=quat, group=group, parent=None))
        return len(parts)-1

    def nodepos(i, name):
        cfg = info[i]['cfg']
        raw = cfg.get('node_stack_'+name)
        for module in cfg.nodes('MODULE'):
            if module.get('name') == 'ModulePartVariants':
                for variant in module.nodes('VARIANT'):
                    if variant.get('name') == module.get('baseVariant'):
                        for nodes in variant.nodes('NODES'):
                            raw = nodes.get('node_stack_'+name, raw)
        if raw is None: raise ValueError(f'Missing {name} on {info[i]["key"]}')
        scale = float(cfg.get('rescaleFactor',1))
        return tuple(x*scale for x in vector(raw))

    def connect(parent, child, pnode=None, cnode=None):
        p,c = parts[parent],parts[child]
        p.values.append(('link',c.get('part')))
        info[child]['parent']=parent
        delta=tuple(a-b for a,b in zip(info[child]['pos'],info[parent]['pos']))
        c.set('attPos',fmt(delta))
        c.set('attPos0',fmt(delta))
        if pnode:
            p.values.append(('attN',pnode+','+c.get('part')))
            c.values.append(('attN',cnode+','+p.get('part')))
        else:
            c.set('attm',1)
            c.values.append(('srfN','srfAttach,'+p.get('part')))

    def stack(parent,key,stage=-1,group='orbiter',up=False, pnode=None):
        pnode = pnode or ('top' if up else 'bottom')
        cnode = 'bottom' if up else 'top'
        cfg = configs[key]
        if cfg.get('node_stack_'+cnode) is None:
            cnode = next(k.removeprefix('node_stack_') for k,v in cfg.values
                         if k.startswith('node_stack_'+cnode))
        childlocal = vector(cfg.get('node_stack_'+cnode))
        scale = float(cfg.get('rescaleFactor',1))
        childlocal=tuple(v*scale for v in childlocal)
        p = info[parent]['pos']
        attachment = nodepos(parent,pnode)
        pos = tuple(a+b-c for a,b,c in zip(p,attachment,childlocal))
        i=add(key,pos,stage,group)
        connect(parent,i,pnode,cnode)
        return i

    def radial(parent,key,offset,quat=identity,stage=-1,group='orbiter'):
        p=info[parent]['pos']
        i=add(key,tuple(a+b for a,b in zip(p,offset)),stage,group,quat)
        connect(parent,i)
        return i

    # Kerbolsegler: solar orbiter. Same probe as Dunamilan (RA-15 for the long way
    # home, panels, thermometer). The transfer stage stays attached and flies the
    # retrograde ejection and the perihelion trim.
    # Payload on top of it, inside the fairing: RA-15 relay, RC-001S probe, Z-1k
    # battery with two OX-4L panels, thermometer and barometer.
    def yaw(deg):
        a=math.radians(deg)
        return (0,math.sin(a/2),0,math.cos(a/2))

    def around(r,deg,y):
        a=math.radians(deg)
        return (r*math.sin(a),y,r*math.cos(a))

    probe=add('probeStackSmall',(0,28,0),group='orbiter')
    stack(probe,'RelayAntenna50',group='orbiter',up=True)
    battery=stack(probe,'batteryBank',group='orbiter')
    for angle in (90,270):
        radial(battery,'solarPanels4',around(.63,angle,0.0),yaw(angle-90),group='orbiter')
    radial(battery,'sensorThermometer',around(.63,0,0.0),yaw(0),group='orbiter')
    radial(battery,'sensorBarometer',around(.63,180,0.0),yaw(180),group='orbiter')
    fairing=stack(battery,'fairingSize1',3,'transfer')
    transfer=stack(fairing,'fuelTank.long',group='transfer')
    t_engine=stack(transfer,'liquidEngine3.v2',2,'transfer')
    core_sep=stack(t_engine,'Decoupler.1',2,'core')
    adapter=stack(core_sep,'largeAdapter',group='core')
    core1=stack(adapter,'Rockomax32.BW',group='core')
    core2=stack(core1,'Rockomax32.BW',group='core')
    core_engine=stack(core2,'engineLargeSkipper.v2',5,'core')

    # Fairing shape, NOT yet measured in the game: battery + probe + folded RA-15
    # are ~1.4 m tall, the folded panels and sensors stay within ~0.9 m radius.
    profile=[(0,.75),(.4,1.0),(1.4,1.0),(1.9,.8),(2.3,.45),(2.5,.2)]
    module=next(m for m in parts[fairing].nodes('MODULE') if m.get('name')=='ModuleProceduralFairing')
    module.children=[c for c in module.children if c.name!='XSECTION']
    for h,r in profile:
        module.children.append(Node('XSECTION',[('h',f'{h:g}'),('r',f'{r:g}')]))
    module.set('nArcs',2)
    module.set('fsm','st_idle')

    # Launcher identical to Munfalke 1 (so its tested ascent logic applies).
    for sign in (-1,1):
        dec=radial(core2,'radialDecoupler',(sign*1.25,1.0,0),
                   identity if sign<0 else (0,1,0,0),4,'booster')
        booster=radial(dec,'solidBooster1-1',(sign*.84,.7,0),
                       (0,sign*math.sqrt(.5),0,math.sqrt(.5)),5,'booster')
        stack(booster,'noseCone',group='booster',up=True)
        for side in (-1, 1):
            a = sign * side * math.pi / 4
            q = qmul((0, math.sin(a/2), 0, math.cos(a/2)), (0, 0, -sign*math.sqrt(.5), math.sqrt(.5)))
            if side < 0:
                q = qmul(q, (0, 1, 0, 0))
            radial(booster, 'sepMotor1', (sign*.44, 0, side*.44), q, 4, 'booster')
    # Two launch clamps between the boosters: ground power while the rocket waits
    # on the pad for the transfer window (the solar panels are inside the fairing,
    # the battery alone would be empty after a few days of time warp). Released at liftoff.
    for angle in (0,180):
        q=yaw(angle+180)
        clamp=radial(core2,'launchClamp1',around(1.25+.352,angle,0),q,5,'clamp')
        module=next(m for m in parts[clamp].nodes('MODULE') if m.get('name')=='LaunchClamp')
        module.set('towerRot',fmt((-q[0],-q[1],-q[2],q[3])))   # keeps the tower vertical
    for angle in (45,135,225,315):
        a=math.radians(angle)
        radial(core2,'R8winglet',(-1.65*math.cos(a),-1.1,1.65*math.sin(a)),yaw(angle),group='core')

    bottom=min(info[core_engine]['pos'][1]-1.362,
               *(x['pos'][1]-3.914617 for x in info if x['key']=='solidBooster1-1'))
    shift=1.5-bottom
    for i,n in enumerate(parts):
        p=info[i]['pos']; p=(p[0],p[1]+shift,p[2]); info[i]['pos']=p; n.set('pos',fmt(p))
    parts[probe].set('attPos0',parts[probe].get('pos'))

    identifiers={p.get('part') for p in parts}
    assert len(identifiers)==len(parts)
    assert sum(x['parent'] is not None for x in info)==len(parts)-1
    for i,p in enumerate(parts):
        cfgmods={m.get('name') for m in info[i]['cfg'].nodes('MODULE')}
        for m in p.nodes('MODULE'):
            assert m.get('name') in cfgmods, (info[i]['key'],m.get('name'))
        for k,v in p.values:
            if k=='link': assert v in identifiers
            if k in ('attN','srfN'): assert v.split(',')[1] in identifiers
        if info[i]['parent'] is not None:
            assert info[i]['parent']<i
    stage_names={5:'Skipper + 2 Thumper: launch',4:'Separate boosters + ignite 4 Sepratrons',
                 3:'Jettison payload fairing (above the atmosphere)',
                 2:'Separate core + ignite the orbiter Terrier'}
    active_stages={int(p.get('istg')) for p in parts if int(p.get('istg'))>=0}
    assert active_stages==set(stage_names), active_stages

    densities={'LiquidFuel':.005,'Oxidizer':.005,'SolidFuel':.0075,
               'MonoPropellant':.004,'Ablator':.001,'ElectricCharge':0}
    masses={g:{'wet':0.,'dry':0.,'propellant':0.} for g in ('orbiter','transfer','core','booster')}
    for p,x in zip(parts,info):
        if x['group']=='clamp':
            continue      # stays on the ground
        mass=float(x['cfg'].get('mass',0))
        resources={r.get('name'):float(r.get('amount',0)) for r in p.nodes('RESOURCE')}
        wet=mass+sum(v*densities.get(k,0) for k,v in resources.items())
        prop=sum(resources.get(k,0)*densities[k] for k in ('LiquidFuel','Oxidizer','SolidFuel'))
        g=masses[x['group']];g['wet']+=wet;g['dry']+=wet-prop;g['propellant']+=prop
    land=masses['orbiter']; trans=masses['transfer']; core=masses['core']; boost=masses['booster']
    landwet=land['wet']; transwet=landwet+trans['wet']; corewet=transwet+core['wet']; wet=corewet+boost['wet']
    dv=lambda isp,w,p:isp*9.80665*math.log(w/(w-p))
    coreflow=650/(320*9.80665); boostflow=600/(210*9.80665)
    ascent_solid = boost['propellant'] - 4*8*.0075
    boosttime=ascent_solid/boostflow
    usedcore=coreflow*boosttime
    boostdv=1250/(coreflow+boostflow)*math.log(wet/(wet-ascent_solid-usedcore))
    coredv=dv(320,corewet-usedcore,core['propellant']-usedcore)
    report={'craft':'Kerbolsegler','part_count':len(parts),'crew':0,'mass_t':round(wet,3),
            'sea_level_launch_twr':round((650*280/320+600*175/210)/(wet*9.80665),2),
            'orbiter_dry_mass_t':round(land['dry']+trans['dry'],3),
            'fairing':{'profile_h_r_m':profile,'measured_in_game':False},
            'ideal_vacuum_delta_v_m_s':{'parallel_booster_burn':round(boostdv),
                'remaining_core':round(coredv),
                'orbiter':round(dv(345,transwet,trans['propellant']))},
            'needed_m_s':{'ejection_perihelion_5_3_Gm':1710,'perihelion_trim':100,
                          'source':'vis-viva: Kerbin 13.6 Gm, perihelion at Moho distance, from 80 km'},
            'masses_t':masses,'stages':stage_names,
            'validation':'Static checks by this script only; not yet loaded or flown in the game.'}
    d=report['ideal_vacuum_delta_v_m_s']; need=report['needed_m_s']
    assert report['sea_level_launch_twr']>1.3
    assert d['orbiter'] > 1.15*sum(v for v in need.values() if isinstance(v,(int,float))), d
    craft=Node('ROOT', [('ship','Kerbolsegler'),('version','1.12.5'),
        ('description','Solar orbiter: perihelion at Moho distance, on the Munfalke 1 launcher with the Dunabussard transfer stage as its engine, flown by kRPC (github.com/toczler/ksp-kerbolsegler). Stages: 5 launch (2 launch clamps for ground power), 4 boosters, 3 fairing, 2 core off + Terrier.'),
        ('type','VAB'),('size',fmt((6, max(x['pos'][1] for x in info)+1,4))),
        ('steamPublishedFileId','0'),('persistentId','2612060999'),('rot','0,0,0,1'),
        ('missionFlag','Squad/Flags/default'),('vesselType','Probe')],parts)
    output='\n'.join(craft.render())+'\n'
    assert len(parse(output).nodes('PART'))==len(parts)
    out=ROOT/'craft';out.mkdir(exist_ok=True)
    (out/'Kerbolsegler.craft').write_text(output,encoding='utf-8')
    (out/'Kerbolsegler-checks.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ksp', help='KSP installation directory')
    args = parser.parse_args()
    main(args.ksp)
