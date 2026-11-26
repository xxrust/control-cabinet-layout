"""Acceptance fixtures for both saved CP-01 cabinets. Run with stock Python."""
import csv
from math import dist, isclose, pi
from pathlib import Path
import struct
import sys
from time import perf_counter
from xml.etree import ElementTree
from zipfile import ZipFile

sys.dont_write_bytecode = True
from autoroute import autoroute
import capsule_check as cc
from capsule_check import check_routes

import os
ROOT = Path(os.environ.get('CABINET_FIXTURE_ROOT', '__optional_local_fixtures__'))
SPLIT = '左右分槽优化版'
SHARED = '共槽去隔板版'
DUCTS = {
    SPLIT: [('AC-B', 45, 52.5, 113, True), ('MID-L', 45, 268.5, 158, True),
            ('V-MID', 215.5, 40, 320, False), ('DC-T', 228, 347.5, 127, True),
            ('DC-B', 228, 52.5, 72, True)],
    SHARED: [('AC2', 90, 60, 140, True), ('MID', 90, 216, 245, True),
             ('DC-T', 155, 347, 180, True), ('DC-V', 347.5, 200, 158, False)]
}
# Archived ElectricalDevice.Shape.optimalBoundingBox, relative to Placement.
# Round outwards to 0.001 mm to enclose the full catalogue geometry.
LOCAL_BOX = {
    'XP1': (-42.851, -71.951, -42.851, 42.851, .001, 42.851),
    'PLC1': (-45.001, -48.550, -3.501, 45.001, 45.251, 80.201),
    'YV1': (-32.301, -30.001, -.001, 68.501, 30.001, 59.501),
    'X0': (-15.151, -33.300, -7.301, 16.101, 24.921, 40.001),
    'QF1': (-17.700, -47.701, -5.436, 17.701, 46.200, 68.865),
    'X1': (-15.426, -45.100, -7.161, 15.426, 24.921, 48.031),
    'PS1': (-13.501, -61.001, -5.501, 13.501, 65.601, 96.505),
    'X2': (-12.351, -23.944, -7.161, 10.151, 45.100, 48.031),
}


def fixture(case):
    directory = ROOT/case
    with (directory/'wiring.csv').open(encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f, delimiter=';'))
    wires, obstacles, ports = [], {}, {}
    # panel_parts.equipment offsets are saved as terminal placements with a
    # one-millimetre attachment offset. Cross-check each against BOTH wire ends.
    with ZipFile(directory/'cabinet.FCStd') as z:
        objects = {o.get('name'): o for o in
                   ElementTree.fromstring(z.read('Document.xml')).find('ObjectData')}
        def prop(obj, key):
            return obj.find(f"Properties/Property[@name='{key}']")[0]
        def origin(obj):
            return tuple(float(prop(obj, 'Placement').get('P'+k)) for k in 'xyz')
        cables = {}
        for name, obj in objects.items():
            label = prop(obj, 'Label').get('value')
            if name.startswith('ElectricalDevice'):
                p = origin(obj)
                obstacles[label] = tuple(v+p[i%3] for i, v in enumerate(LOCAL_BOX[label]))
            elif name.startswith('CableTerminal'):
                x, y, h = origin(obj)
                ports[label] = (x, y+1, h)
            elif name.startswith('Cable'):
                cables[label] = obj
        for row in rows:
            name = row['wire_number']
            cable = cables[name]
            path = objects[prop(cable, 'Base').get('value')]
            p = origin(path)
            data = z.read(prop(path, 'Points').get('file'))
            dev, dst = row['from_element_label'], row['to_element_label']
            a, b = (ports[f"{row[s+'_element_label']}_{row[s+'_terminal']}"] for s in ('from', 'to'))
            for offset, pin in ((4, a), (len(data)-24, b)):
                local = struct.unpack_from('<3d', data, offset)
                assert dist(pin, tuple(t+v for t, v in zip(p, local))) < 1e-8
            zones = prop(cable, 'WiringDuct').get('value').split('+')
            wires.append(dict(wire_number=name, start=a, end=b, from_device=dev,
                              to_device=dst, diameter=float(prop(cable, 'Diameter').get('value')),
                              allowed_ducts=zones))
    return DUCTS[case], wires, obstacles


def check_filleted_entry(path, duct, face, radius):
    # On the finished bend, check the approach in front view for the last
    # 10 mm outside the metal. The crossing itself must be a straight chord.
    lead = []
    normal, axis = duct.side, duct.axis
    sign = 1 if face > duct.center else -1
    for _, a, b, sagitta in cc.pieces(path, radius):
        lead.append((a, b))
        span = cc.clip(a, b, duct.box)
        if span and span[1]-span[0] > 1e-8:
            assert not sagitta and a[axis] == b[axis] and a[2] == b[2]
            break
    else:
        raise AssertionError(('Rounded wire missed comb', duct.name))
    for a, b in reversed(lead):
        assert abs(a[axis]-b[axis]) <= .15*abs(a[normal]-b[normal])+1e-8, (duct.name, a, b)
        if sign*(a[normal]-face) >= 10-1e-8:
            break


def terminal_entry(path, ducts, radius):
    """Inspect the first duct reached from a terminal, in either travel direction."""
    for i, (a, b) in enumerate(zip(path, path[1:])):
        hits = []
        for d in ducts:
            span = cc.clip(a, b, d.box)
            if span and span[1]-span[0] > 1e-8:
                hits.append((span[0], d))
        if not hits:
            # A small transverse set may be formed close to a facing socket.
            dx, dy = abs(b[0]-a[0]), abs(b[1]-a[1])
            assert min(dx, dy) <= .55*max(dx, dy)+1e-8, (a, b)
            continue
        t, d = min(hits, key=lambda hit: hit[0])
        contact = cc.along(a, cc.sub(b, a), t)
        axis, normal = d.axis, d.side
        if isclose(abs(contact[normal]-d.center), 12.5, abs_tol=1e-7):
            assert a[axis] == b[axis] and a[2] == b[2], (d.name, a, b)
            assert min(abs(a[axis]-u) for u in d.slots) <= d.slot_width/2, (d.name, a)
            # clean() can merge outer/inner with the external leg. Measure
            # back from the physical wall to the nominal outer point and knee.
            outside_outer = abs(a[normal]-contact[normal])-(radius+2)
            assert outside_outer >= 3-1e-8, (d.name, a, outside_outer)
            check_filleted_entry(path, d, contact[normal], radius)
            return d.name, 'side', a[axis]
        assert contact[axis] in (d.start, d.end), (d.name, contact)
        if t == 0 and i:
            a, b = path[i-1], a
        assert a[normal] == b[normal] and a[2] == b[2], (d.name, a, b)
        return d.name, 'mouth', contact[axis]
    raise AssertionError('Terminal lead never reaches a duct')


def run(case):
    ducts, wires, obstacles = fixture(case)
    assert len(wires) == 19 and len(obstacles) == 8
    start = perf_counter()
    result = autoroute(ducts, wires, obstacles)
    report = check_routes(result['routes'], wires, ducts, obstacles)
    elapsed = perf_counter()-start
    assert report['passed'], report
    assert set(result['routes']) == {w['wire_number'] for w in wires}
    assert not any(report[k] for k in ('wire_collisions', 'wall_collisions', 'obstacle_collisions'))
    print(f'{case}: 19/19, 0 collisions, {elapsed:.3f} s '
          f'(route {result["elapsed_s"]:.3f} + check {report["elapsed_s"]:.3f}), '
          f'peak fill {max(result["fill_ratios"].values()):.2%}')
    channels = [cc.Duct(data, 12.6) for data in ducts]
    for w in wires:
        name = w['wire_number']
        path = result['routes'][name]
        entry = terminal_entry(path, channels, 8)
        exit_entry = terminal_entry(path[::-1], channels, 8)
        if case == SPLIT:
            # Historical acceptance put each neighboring pin in a distinct
            # tooth. Shared slots are valid; retain the duct/face requirement
            # and use the old excursion as an upper bound for these ends.
            previous = {'W11': ('DC-T', 298), 'W16': ('DC-T', 308),
                        'W12': ('DC-T', 318), 'W13': ('V-MID', 330),
                        'W14': ('V-MID', 340)}
            if name in previous:
                dn, old_slot = previous[name]
                duct = next(d for d in channels if d.name == dn)
                pin = w['end'][duct.axis]
                assert exit_entry[:2] == (dn,'side'), (name,exit_entry)
                assert abs(exit_entry[2]-pin) <= abs(old_slot-pin)+1e-7, (name,exit_entry)
            if name == 'W16':
                assert entry[:2] == ('MID-L','side') and abs(entry[2]-145) < 1, entry
        pieces = list(cc.pieces(path, 8))
        visited = set()
        for data in ducts:
            duct = cc.Duct(data, 12.6)
            for _, a, b, _ in pieces:
                span = cc.clip(a, b, duct.box)
                if span and (span[1]-span[0])*dist(a, b) > .01:
                    visited.add(duct.name)
                    break
        assert visited == set(w['allowed_ducts']), (name, visited, w['allowed_ducts'])
        if name in ('W06', 'W07', 'W08'):
            # AC-B opens to the right of the split cabinet, AC2 to the left.
            duct, mouth_x = ('AC-B', 158) if case == SPLIT else ('AC2', 90)
            assert exit_entry == (duct, 'mouth', mouth_x), (name, exit_entry)
            pin_x = w['end'][0]
            assert any(b[0] == pin_x and (a[0]-mouth_x)*(pin_x-mouth_x) <= 0
                       and a[1:] == b[1:] for a, b in zip(path, path[1:]))
            if case == SPLIT:
                mouth = (158, 44.5, 16., 158, 60.5, 42.)
                assert any(a[0] <= 158 < b[0] and cc.clip(a, b, mouth)
                           for _, a, b, _ in pieces)
        if name in ('W17', 'W18', 'W19', 'W08', 'W09', 'W10'):
            top = name in ('W09', 'W10')
            device = w['from_device'] if top else w['to_device']
            pin, tip = path[:2] if top else path[-1:-3:-1]
            tangent = pieces[0][2] if top else pieces[-1][1]
            sign = 1 if top else -1
            face = obstacles[device][4 if top else 1]
            assert pin[::2] == tip[::2] and sign*(tip[1]-face) >= 6
            assert sign*(tangent[1]-face) >= w['diameter']/2
            assert all(cc.clip(tip, tip, cc.Duct(d, 12.6).box) is None for d in ducts)
        if case == SHARED and w['from_device'] == 'X2':
            # DC-T leaves too little room for the normal Y-face bend at X2.
            pin, tip = path[:2]
            assert pin[1:] == tip[1:]
            assert tip[0] <= obstacles['X2'][0]-6 or tip[0] >= obstacles['X2'][3]+6
        if w['from_device'] == 'XP1':
            assert path[0][::2] == path[1][::2] and path[1][1] >= path[0][1]+9
        print(f'  {name} {result["lengths_mm"][name]:.1f} mm')
    assert elapsed < .5, elapsed


def inspect_path(points, ducts=(), obstacles=(), **wire_options):
    w = dict(wire_number='probe', start=points[0], end=points[-1], diameter=2, **wire_options)
    return check_routes({'probe': points}, [w], ducts, obstacles)


def test_checker_boundaries():
    duct = [('H', 0, 0, 100, True)]
    def tap(x, z, outer=-25):
        return inspect_path([(x, outer, z), (x, 0, z), (x+25, 0, z)], duct)
    assert tap(20, 30)['passed']
    assert tap(20.89, 30)['passed']
    for bad in (tap(20.91, 30), tap(25, 30), tap(20, 21), tap(20, 46),
                tap(20, 30, -20)):
        assert bad['wall_collisions']
    assert inspect_path([(-10, 0, 30), (25, 0, 30)], duct)['passed']
    assert inspect_path([(-10, 10, 30), (25, 10, 30)], duct)['wall_collisions']
    assert inspect_path([(-10, 0, 13), (25, 0, 13)], duct)['wall_collisions']
    assert inspect_path([(10, 0, 60), (10, 0, 32)], duct)['wall_collisions']
    # The centerline stays outside the duct, but the insulation grazes a tooth.
    assert inspect_path([(25, 13, 28), (25, 13, 38)], duct)['wall_collisions']

    # The radius-8 arc bulges away from the sharp vertex. A narrow obstacle
    # intercepts the arc where both unfilleted straight segments miss it.
    path = [(0, 0, 30), (20, 0, 30), (20, 20, 30)]
    box = {'clip': ((17.5, 2.2, 29), (17.8, 2.5, 31))}
    assert inspect_path(path, obstacles=box)['obstacle_collisions']
    assert inspect_path(path, obstacles=box, fillet_radius=0)['passed']
    assert isclose(cc.filleted_length(path, 8), 24+4*pi)
    assert inspect_path([(0, 0, 0), (5, 0, 0), (5, 10, 0)])['passed'] is False
    cap = {'D': ((-20, -20, -5), (10, 20, 5))}
    assert inspect_path([(0, 0, 0), (30, 0, 0)], obstacles=cap, from_device='D')['passed']
    # The design vertex clears the box, but the fillet starts inside it.
    assert inspect_path([(0, 0, 0), (15, 0, 0), (15, 20, 0)], obstacles=cap,
                        from_device='D')['obstacle_collisions']
    # Only the attached straight qualifies, including when the path doubles back.
    assert inspect_path([(0, 0, 0), (30, 0, 0), (30, 3, 0), (0, 3, 0)],
                        obstacles=cap, from_device='D', to_device='other', fillet_radius=0)['obstacle_collisions']
    # A specified socket direction overrides the nearest inferred face.
    assert inspect_path([(0, 0, 0), (0, 0, 15)], obstacles=cap,
                        from_device='D', start_direction=[0, 0, 2])['passed']
    assert inspect_path([(0, 0, 0), (30, 0, 0)], obstacles={'other': ((3,-1,-1),(4,1,1))},
                        from_device='D')['obstacle_collisions']
    # An explicit direction at a remote pin cannot exempt an intervening box.
    assert inspect_path([(-40, 0, 0), (30, 0, 0)], obstacles=cap,
                        from_device='D', start_direction=(1, 0, 0))['obstacle_collisions']
    assert isclose(cc.segment_box_distance2((-2, 0, 2), (0, -2, 2), (0,0,0,1,1,1)), 3)

    for z, passes in ((2.199, False), (2.201, True)):
        paths = {'a': [(-20, 0, 0), (20, 0, 0)], 'b': [(0, -20, z), (0, 20, z)]}
        wires = [dict(wire_number=n, start=p[0], end=p[-1], diameter=2) for n,p in paths.items()]
        report = check_routes(paths, wires, [])
        assert report['passed'] == passes and bool(report['wire_collisions']) != passes


def test_terminal_pocket_grazes():
    # Terminal-adjacent segments from the previous split-cabinet routes.
    _, wires, obstacles = fixture(SPLIT)
    for name, side, device, previous in (
            ('W18', 'end', 'X0', (75, 75, 26)),
            ('W08', 'end', 'PS1', (176, 49.5, 30.5)),
            ('W09', 'start', 'PS1', (175, 246, 30.5)),
            ('W10', 'start', 'PS1', (185, 246, 26))):
        wire = next(w for w in wires if w['wire_number'] == name)
        pin = wire[side]
        path = [pin, previous] if side == 'start' else [previous, pin]
        probe = dict(wire, start=path[0], end=path[1])
        report = check_routes({name: path}, [probe], [], {device: obstacles[device]})
        assert [(h['wire'], h['obstacle']) for h in report['obstacle_collisions']] == [(name, device)]


def test_facing_duct():
    # The nearer vertical side duct would need an extra external elbow.
    ducts = [('side', -38, -30, 65, False), ('facing', -30, 44, 100, True)]
    wire = dict(wire_number='facing', start=(0, 0, 35), end=(20, 0, 35),
                diameter=2, start_direction=(0, 1, 0), end_direction=(0, 1, 0))
    channels = [cc.Duct(d, 12.6) for d in ducts]
    for start, end in ((wire['start'], wire['end']), (wire['end'], wire['start'])):
        probe = dict(wire, start=start, end=end)
        route = autoroute(ducts, [probe])['routes']['facing']
        assert terminal_entry(route, channels, 8) == ('facing', 'side', start[0])
        assert terminal_entry(route[::-1], channels, 8) == ('facing', 'side', end[0])


def test_grid():
    horizontal = ('H', 0, 0, 100, True)
    for second, goal in [(('cross', 50, -50, 100, False), (50, 50, 26)),
                         (('tee', 112.5, -50, 100, False), (112.5, 50, 26)),
                         (('extension', 100, 0, 100, True), (200, 0, 26))]:
        ducts = [horizontal, second]
        w = dict(wire_number='test', start=(0, 0, 26), end=goal, diameter=2,
                 allowed_ducts=['H', second[0]])
        result = autoroute(ducts, [w])
        assert check_routes(result['routes'], [w], ducts)['passed']
        assert all(isclose(v, pi/416) for v in result['fill_ratios'].values())
    # Alternating overhead and floor obstructions force two changes in layer.
    ducts = [('H', 0, 0, 180, True)]
    w = dict(wire_number='test', start=(0, 0, 26), end=(180, 0, 26), diameter=2)
    obstacles = {str(x): ((x,-13,a), (x+5,13,b)) for x,a,b in
                 [(45,0,34), (85,31,55), (125,0,34)]}
    result = autoroute(ducts, [w], obstacles, profile={'lanes':[0], 'layers':[26,35,40]})
    assert check_routes(result['routes'], [w], ducts, obstacles)['passed']
    assert max(p[2] for p in result['routes']['test']) >= 35


def test_composite_terminal_subparts():
    # A tall L/N block beside a shorter PE block on the same DIN-rail strip
    # must not create a phantom obstacle beneath the shorter PE terminal.
    from types import SimpleNamespace
    def fake_box(lo, hi):
        b = SimpleNamespace(XMin=lo[0], YMin=lo[1], ZMin=lo[2],
                            XMax=hi[0], YMax=hi[1], ZMax=hi[2])
        return SimpleNamespace(Shape=SimpleNamespace(BoundBox=b))
    strip = SimpleNamespace(
        Placement=SimpleNamespace(Base=SimpleNamespace(x=137., y=140., z=20.1)),
        Base=SimpleNamespace(Links=[
            fake_box((-10.28, -45.1, -7.16), (-0.28, 23.2, 48.03)),  # tall L/N
            fake_box((1.93, -32.88, -6.85), (8.08, 24.92, 40.0)),    # shorter PE
        ]),
        Shape=SimpleNamespace(BoundBox=SimpleNamespace(
            XMin=126.72, YMin=94.9, ZMin=12.94, XMax=145.08, YMax=164.92, ZMax=68.13)),
    )
    obstacles = cc.extract_device_obstacles({'X1': strip})
    assert len(obstacles) == 2 and all(o['name'] == 'X1' for o in obstacles)
    ducts = [('AC-B', 45, 52.5, 113, True)]
    wire = dict(wire_number='pe_drop', start=(141.975, 105.6, 33.1),
                end=(184.61, 81.0, 106.6), from_device='X1', diameter=2.728,
                allowed_ducts=['AC-B'])
    result = autoroute(ducts, [wire], obstacles)
    path = result['routes']['pe_drop']
    # Must exit straight downward (-Y) from the PE block, not sideways (+X).
    assert path[0][0] == path[1][0] and path[1][1] < path[0][1] - 6
    assert check_routes(result['routes'], [wire], ducts, obstacles)['passed']


def test_split_cabinet():
    run(SPLIT)


def test_shared_cabinet():
    run(SHARED)


if __name__ == '__main__':
    test_terminal_pocket_grazes()
    test_composite_terminal_subparts()
    test_split_cabinet()
    test_shared_cabinet()
    test_checker_boundaries()
    test_facing_duct()
    test_grid()
