#!/usr/bin/env python3
"""Build the offline ontology inspector from the canonical component library."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

sys.dont_write_bytecode = True
from asset_locator import resolve_asset_path
from ontology import DEFAULT_ASSET_ROOT, LIB_DIR, _file_sha256, load_library, load_terminations

INSPECTOR = LIB_DIR / "inspector"
TOL = 1e-5
BOUNDS_TOL = 0.25
STEP_PREFIX = "ONTOLOGY_INSPECTOR_RESULT "
FREECAD_MAC = Path("/Applications/FreeCAD.app/Contents/Resources")
AXES = ("right", "top", "front"), ("left", "bottom", "rear")

STYLES = {
    **dict.fromkeys(("screw_m3", "screw_m3_5", "screw_m4", "inlet_screw",
                     "box_clamp", "spring_cage"), "bare_or_ferrule"),
    "plug_terminal": "pluggable_terminal_block",
    "rj45": "rj45_connector",
    "jst_smr_3p": "jst_connector",
    "iec_c14": "iec_c14_inlet",
    "idc_mil": "mil_idc_header",
    "aviation_pin": "m12_circular",
    "factory_plug": "oem_dedicated_plug",
    "pass_through_gland": "pass_through_entry",
}
MATES = {
    "rj45_connector": "RJ45_PLUG",
    "jst_connector": "JST_3P_PLUG",
    "iec_c14_inlet": "IEC_C13_PLUG",
}
# Display envelopes only. An archived/catalog dimension always takes precedence.
ENVELOPES = {
    "bare_or_ferrule": (3.0, 3.0, 6.0, "round"),
    "pluggable_terminal_block": (8.0, 9.0, 12.0, "keyed"),
    "rj45_connector": (11.7, 8.2, 9.0, "keyed"),
    "jst_connector": (5.5, 7.8, 7.0, "keyed"),
    "iec_c14_inlet": (22.0, 15.0, 8.0, "keyed"),
    "mil_idc_header": (8.5, 42.0, 7.5, "keyed"),
    "m12_circular": (12.0, 12.0, 10.0, "round"),
    "oem_dedicated_plug": (8.0, 8.0, 8.0, "keyed"),
    "integral_lead": (2.0, 2.0, 2.0, "round"),
    "pass_through_entry": (8.0, 8.0, 5.0, "frame"),
}


def vector(value):
    if (isinstance(value, (list, tuple)) and len(value) == 3
            and all(isinstance(n, (int, float)) and not isinstance(n, bool)
                    and math.isfinite(n) for n in value)):
        return tuple(value)
    return None


def unit(value):
    value = vector(value)
    if value is not None and math.hypot(*value) > TOL:
        return tuple(n / math.hypot(*value) for n in value)
    return None


def overlap(a, b, bounds):
    """Return the inclusive interval of a segment clipped by a box or XY rectangle."""
    low, high = 0.0, 1.0
    for start, end, mn, mx in zip(a, b, *bounds):
        delta = end - start
        if abs(delta) <= TOL:
            if not mn - TOL <= start <= mx + TOL:
                return None
            continue
        first, last = sorted(((mn - start) / delta, (mx - start) / delta))
        low, high = max(low, first), min(high, last)
        if low > high + 1e-12:
            return None
    return low, high


def component_bounds(component):
    dims = component["step"].get("bounds_size_mm", component["dimensions_mm"])
    values = vector([dims["width"], dims["height"], dims["depth"]])
    if values is None or min(values) <= 0:
        raise ValueError(f"{component['id']}: dimensions_mm 必须为有限正数")
    w, h, d = values
    return [[-w / 2, -h / 2, 0], [w / 2, h / 2, d]]


def archived_segments(terminal):
    waypoints = terminal.get("lead_waypoints_mm", [])
    if not isinstance(waypoints, list):
        return None
    points = [vector(point) for point in
              [terminal.get("lead_start_mm", terminal.get("contact_point_mm")), *waypoints, terminal.get("entry_point_mm")]]
    if any(point is None for point in points):
        return None
    # Identical contact/waypoint positions do not advance the lead.
    segments = []
    for a, b in zip(points, points[1:]):
        if math.dist(a, b) > TOL:
            segments.append((a, b))
    return segments


def interface(terminal, catalog):
    style = terminal.get("terminal_style")
    spec = terminal.get("recommended_termination")
    category = STYLES.get(style)
    if terminal.get("connection_geometry") == "integral_lead":
        return "integral_lead", None, []
    by_mate = {value: key for key, value in MATES.items()}.get(spec)
    if spec in ("MIL34_IDC_PLUG", "MIL40_IDC_PLUG"):
        by_mate = "mil_idc_header"
    declared = terminal.get("interface_category")
    if style == "factory_plug":
        category = declared or by_mate or category
    category = category or declared or by_mate
    if category not in ENVELOPES:
        return None, None, ["接口类型待确认"]
    issues = []
    if declared and declared != category:
        issues.append(f"归档分类 {declared} 与 {style} 冲突")
    mate = MATES.get(category)
    if category == "mil_idc_header":
        descriptor = f"{terminal.get('name', '')} {terminal.get('plug_group', '')} {spec or ''}"
        harness = catalog.get(spec, {})
        if (harness.get("type") == "PREFAB_HARNESS" and harness.get("interface_category") == category
                and harness.get("contact_count") == terminal.get("contact_count")):
            mate = spec
        elif re.search(r"(?:MIL|IDC)[- _]?40(?:\b|_)", descriptor, re.I):
            mate = "MIL40_IDC_PLUG"
        elif re.search(r"(?:MIL|IDC)[- _]?34(?:\b|_)", descriptor, re.I):
            mate = "MIL34_IDC_PLUG"
        else:
            issues.append("IDC 针数、键位和配对母头待确认")
    if mate and spec != mate:
        issues.append(f"已归档 {spec or '—'}，需核对 {mate}")
    mating = terminal.get("mating_plug") or {}
    rule = catalog.get(spec, {})
    if spec and (not rule or style not in rule.get("compatible_styles", [])):
        issues.append("归档端接规格缺失或与端子样式不兼容")
    return category, mate, issues


def port_face(terminal, bounds, contact, normal):
    declared = terminal.get("port_face")
    if declared in (*AXES[0], *AXES[1]):
        return declared
    if contact is None:
        return None
    candidates = []
    for axis, (lo, hi) in enumerate(zip(*bounds)):
        # A tolerance for identifying near-face legacy points, never for collision.
        near = min(4.0, (hi - lo) * 0.13)
        if any(not bounds[0][i] - TOL <= contact[i] <= bounds[1][i] + TOL
               for i in range(3) if i != axis):
            continue
        for side, surface, sign in ((0, hi, 1), (1, lo, -1)):
            gap = abs(contact[axis] - surface)
            if gap <= near:
                if AXES[side][axis] == "front" and (normal is None or normal[2] < 0.5) and not terminal.get("lead_waypoints_mm"):
                    continue
                aligned = normal is not None and normal[axis] * sign > 0.995
                candidates.append((gap, not aligned, AXES[side][axis]))
    return min(candidates, default=(0, False, None))[2]


def positive(value, fallback):
    return value if isinstance(value, (int, float)) and math.isfinite(value) and value > 0 else fallback


def plug_dimensions(terminal, category, mate, catalog):
    if category not in ENVELOPES:
        return None
    w, h, length, profile = ENVELOPES[category]
    overrides = terminal.get("mating_plug") or {}
    spec = catalog.get(mate or terminal.get("recommended_termination"), {})
    if spec.get("type") == "PREFAB_HARNESS":
        dims = spec["reference_geometry_mm"]
        return {"width": dims["width"], "height": dims["row_length"], "length": dims["jacket_end"],
                "profile": "harness", "source": "示意尺寸，按厂家产品照片建模"}
    if category == "bare_or_ferrule":
        w = spec.get("tongue_width_mm", spec.get("sleeve_od_mm", w))
        h = spec.get("tongue_thickness_mm", spec.get("sleeve_od_mm", h))
        length = spec.get("sleeve_length_mm", length)
        if spec.get("type") in ("Y_LUG", "R_LUG"):
            profile = "lug"
    archived_length = positive(terminal.get("plug_protrusion_mm"), positive(overrides.get("protrusion_mm"), None))
    return {
        "width": positive(overrides.get("width_mm"), positive(spec.get("plug_width_mm"), w)),
        "height": positive(overrides.get("height_mm"), positive(spec.get("plug_height_mm"), h)),
        "length": archived_length or positive(spec.get("plug_protrusion_mm"), length),
        "profile": profile,
        "source": ("归档配对尺寸" if archived_length else
                   "端接目录尺寸" if spec.get("plug_protrusion_mm") or category == "bare_or_ferrule" and spec else
                   "示意尺寸，待核对配对图纸"),
    }


def route_review(terminal, bounds, mesh, index, face, plug):
    segments = archived_segments(terminal)
    normal = unit(terminal.get("exit_direction"))
    pending = [terminal["port_pending"]] if terminal.get("port_pending") else []
    if pending and terminal.get("contact_point_mm") is None:
        return {"status": "PENDING", "segments": [], "issues": pending, "collision_count": 0}
    rules = []
    if not segments:
        rules.append("缺少有效三维路径")
    if normal is None:
        rules.append("缺少有效退出法向")
    separate_exit = terminal.get("connection_geometry") == "detachable_harness"
    if not separate_exit and face == "front" and (normal is None or normal[2] < 0.999):
        rules.append("正面端口须先沿 +Z 离开器件")
    measured_normal = unit(terminal.get("mating_normal"))
    if not separate_exit and measured_normal is not None and normal is not None and sum(a*b for a,b in zip(measured_normal, normal)) < 0.999:
        rules.append("退出法向与已归档的配合面法向不一致")
    if segments and normal is not None:
        start, end = segments[0]
        delta = unit([b - a for a, b in zip(start, end)])
        if sum(a * b for a, b in zip(delta, normal)) < 0.999:
            rules.append("首段与归档退出法向不一致")
    if segments and face == "front" and not separate_exit:
        datum = vector(terminal.get("mating_face_point_mm"))
        depth = datum[2] if datum else bounds[1][2]
        measured_length = plug and not plug["source"].startswith("示意")
        required_z = depth + plug["length"] if measured_length else depth
        reached = segments[0][0][2]
        for a, b in segments:
            if math.hypot(b[0] - a[0], b[1] - a[1]) > TOL or b[2] < a[2] - TOL:
                break
            reached = b[2]
        if measured_length and reached < required_z - TOL:
            rules.append(f"转向前须直出至 Z ≥ {required_z:g} mm")
        elif not measured_length and reached <= depth + TOL:
            rules.append(f"转向前须沿 +Z 离开正面（Z > {depth:g} mm）")
        for a, b in segments:
            if b[2] < a[2] - TOL:
                inside = overlap(a[:2], b[:2], [corner[:2] for corner in bounds])
                if inside is not None:
                    rules.append("路径须先离开器件 XY 投影再向背板方向退深")
                    break

    collisions = {}
    is_recessed_tunnel = (
        segments is not None
        and len(segments) == 1
        and normal is not None
        and sum(a * b for a, b in zip(unit([segments[0][1][i] - segments[0][0][i] for i in range(3)]), normal)) >= 0.999
        and (segments[0][1][2] >= segments[0][0][2] - TOL or face == "rear" and measured_normal == normal)
    )
    if not is_recessed_tunnel:
        for n, (a, b) in enumerate(segments or []):
            for label, box in (("归档包围盒", bounds), ("STEP 实测包围盒", mesh.get("bounds"))):
                if box is None:
                    continue
                interval = overlap(a, b, box)
                if interval is not None and (n or interval[1] * math.dist(a, b) > 0.05):
                    collisions.setdefault(n, []).append(label)
    native = mesh.get("checks", {}).get(str(index))
    if native is not None and (not is_recessed_tunnel or mesh.get('full_segment_checks')):
        for n in native["hits"]:
            collisions.setdefault(n, []).append("STEP 实体")
    if not mesh["verified"]:
        pending.append("缺少已对齐且来源一致的 STEP 实体")
    elif native is None or native.get("error"):
        pending.append("STEP 实体相交检查未完成")
    return {
        "status": "FAIL" if collisions or rules else "PENDING" if pending else "PASS",
        "segments": [[a, b, collisions.get(i, [])] for i, (a, b) in enumerate(segments or [])],
        "issues": rules + pending,
        "collision_count": len(collisions),
    }


def fallback_boxes(component, bounds, plugs):
    recorded = []
    for feature in component.get("feature_boxes", []):
        lo, hi = vector(feature.get("min_mm")), vector(feature.get("max_mm"))
        if lo is not None and hi is not None and all(a < b for a, b in zip(lo, hi)):
            recorded.append({"min": lo, "max": hi, "feature": True})
    if recorded:
        return recorded
    lo, hi = bounds
    size = [b - a for a, b in zip(lo, hi)]
    inset = [min(0.9, length * 0.06) for length in size]
    boxes = [{"min": [a + m for a, m in zip(lo, inset)],
              "max": [b - m for b, m in zip(hi, inset)], "feature": False}]
    for plug in plugs:
        face = plug["face"]
        if face is None:
            continue
        side = 0 if face in AXES[0] else 1
        axis = AXES[side].index(face)
        center = plug["point"]
        radius = min(7.0, max(1.6, plug["width"] * 0.5, plug["height"] * 0.5))
        lower = [max(v - radius, edge) for v, edge in zip(center, lo)]
        upper = [min(v + radius, edge) for v, edge in zip(center, hi)]
        lower[axis], upper[axis] = ((hi[axis] - inset[axis] * 1.7, hi[axis]) if side == 0
                                   else (lo[axis], lo[axis] + inset[axis] * 1.7))
        if all(a < b for a, b in zip(lower, upper)):
            boxes.append({"min": lower, "max": upper, "feature": True})
    return boxes


def group_plugs(component, terminal_data):
    groups = {}
    for index, (terminal, data) in enumerate(zip(component["terminals"], terminal_data)):
        contact = vector(terminal.get("contact_point_mm"))
        normal = ((0, 0, 1) if data["face"] == "front" else
                  unit(terminal.get("mating_normal")) or unit(terminal.get("exit_direction")))
        if terminal.get("connection_geometry") in ("socket_only", "integral_lead", "passage", "mouth_only"):
            continue
        if contact is None or normal is None or not data["plug"]:
            continue
        group = terminal.get("plug_group")
        # Legacy group inference is for display only. Explicit plug_group wins.
        if not group and data["category"] == "iec_c14_inlet":
            group = "IEC_C13"
        if not group and data["category"] == "pluggable_terminal_block":
            group = f"pluggable:{data['face']}:{normal}:{contact[1]:g}:{contact[2]:g}"
        if not group and data["category"] == "m12_circular":
            group = f"m12:{data['face']}:{normal}"
        key = (group or index, data["category"], tuple(round(n, 4) for n in normal))
        groups.setdefault(key, []).append((index, contact, normal, data))

    plugs = []
    for members in groups.values():
        _, _, normal, data = members[0]
        points = [member[1] for member in members]
        center = [sum(p[i] for p in points) / len(points) for i in range(3)]
        point = vector(component["terminals"][members[0][0]].get("mating_face_point_mm")) or center
        plug = dict(data["plug"])
        # Pick stable, usually X/Y, cross-section axes for the oriented envelope.
        reference = (0, 1, 0) if abs(normal[1]) < 0.9 else (0, 0, 1)
        cross = lambda a, b: (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
        u = unit(cross(reference, normal))
        v = cross(normal, u)
        overrides = component["terminals"][members[0][0]].get("mating_plug") or {}
        if len(members) > 1:
            for field, basis in (("width", u), ("height", v)):
                if positive(overrides.get(field + "_mm"), None) is None:
                    coords = [sum(a * b for a, b in zip(p, basis)) for p in points]
                    plug[field] = max(plug[field], max(coords) - min(coords) + 3.0)
        plugs.append({**plug, "category": data["category"], "point": point,
                      "normal": normal, "face": data["face"], "u": u, "v": v,
                      "terminals": [member[0] for member in members]})
    return plugs


def freecad_commands(executable, console):
    if executable:
        return [([executable, "-B", "-c"], False)]
    if console:
        return [([console, "-c"], True)]
    candidates = []
    if (FREECAD_MAC / "bin/python").is_file():
        candidates.append(([str(FREECAD_MAC / "bin/python"), "-B", "-c"], False))
    candidates.append(([sys.executable, "-B", "-c"], False))
    for name in ("FreeCADCmd", "freecadcmd", "freecad-cli", "FreeCAD", "freecad"):
        path = shutil.which(name)
        if path:
            candidates.append(([path, "-c"], True))
            break
    return candidates


FREECAD_WORKER = r"""
import json
import math
import sys

if sys.platform == 'darwin':
    from pathlib import Path
    module_dir = Path(sys.executable).resolve().parent.parent / 'lib'
    sys.path.insert(0, str(module_dir))
import FreeCAD as App
import Part

ROT_BY_ID = {
    'meanwell_ndr_240_24': [[0, -1, 0], [0, 0, 1], [-1, 0, 0]],
    'keyence_fs_n41n': [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
    'lutze_492076_rj45': [[0, 0, 1], [1, 0, 0], [0, 1, 0]],
    'murr_m12_4pin_bulkhead': [[1, 0, 0], [0, 0, 1], [0, -1, 0]],
    'murr_m12_8pin_bulkhead': [[1, 0, 0], [0, 0, 1], [0, -1, 0]],
    'icotek_kel_u_10': [[1, 0, 0], [0, 0, 1], [0, -1, 0]],
}

def read_job(job):
    shape = Part.read(job['path'])
    if shape.isNull():
        raise ValueError('STEP contains no usable shape')
    rotation = job['rotation'] or ROT_BY_ID.get(job['id'])
    if rotation is not None:
        mat = App.Matrix()
        for i, row in enumerate(rotation, 1):
            for j, number in enumerate(row, 1):
                setattr(mat, 'A' + str(i) + str(j), number)
        if job['rotation'] is not None:
            # Apply the measured rigid frame without converting trimmed analytic faces to splines.
            mat.A14, mat.A24, mat.A34 = job['offset']
            shape.Placement = App.Placement(mat).multiply(shape.Placement)
        else:
            shape = shape.transformGeometry(mat)
    if job['rotation'] is not None:
        box = shape.optimalBoundingBox(False, False)
    else:
        raw_bb = shape.BoundBox
        shape.translate(App.Vector(-raw_bb.Center.x, -raw_bb.Center.y, -raw_bb.ZMin))
        box = shape.BoundBox
    bounds = [[box.XMin, box.YMin, box.ZMin], [box.XMax, box.YMax, box.ZMax]]
    if shape.isNull() or not all(math.isfinite(x) for p in bounds for x in p):
        raise ValueError('STEP contains no usable shape')
    if job['rotation'] is not None:
        import MeshPart
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=job['deflection'],
                                      AngularDeflection=0.45, Relative=False)
        # Bound offline canvas cost on imported spline-heavy assemblies. Simplify the
        # surface within the display tolerance; the intersection checks use the BRep.
        if mesh.CountFacets > 140000:
            mesh.decimate(min(0.12, job['deflection']), 1.0 - 65000 / mesh.CountFacets)
        vertices, faces = mesh.Topology
    else:
        for factor in (1, 2, 4, 8, 16, 32):
            vertices, faces = shape.tessellate(job['deflection'] * factor)
            if len(faces) <= 24000:
                break
        if len(faces) > 24000:
            stride = max(1, (len(faces) + 23999) // 24000)
            faces = faces[::stride]
            used_v = {}
            new_verts = []
            new_faces = []
            for tri in faces:
                nt = []
                for vi in tri:
                    if vi not in used_v:
                        used_v[vi] = len(new_verts)
                        new_verts.append(vertices[vi])
                    nt.append(used_v[vi])
                new_faces.append(nt)
            vertices, faces = new_verts, new_faces
    if not faces:
        raise ValueError('STEP mesh is empty')
    all_solids = shape.Solids
    solids = [(solid, solid.BoundBox) for solid in all_solids
              if solid.Volume > 0]
    solid_ready = bool(solids)
    checks = {}
    if solid_ready:
        for index, segments in job['routes'].items():
            hits, error = [], None
            for i, (a, b) in enumerate(segments):
                va, vb = App.Vector(*a), App.Vector(*b)
                dv = vb - va
                if job['rotation'] is None and i == 0 and dv.Length > 4.0:
                    u = App.Vector(dv)
                    u.normalize()
                    va = va + u * 3.5
                if (vb - va).Length <= 1e-4:
                    continue
                line = Part.makeLine(va, vb)
                try:
                    for solid, sb in solids:
                        if not line.BoundBox.intersect(sb):
                            continue
                        common = solid.common(line)
                        if common.Length > 1e-3:
                            hits.append(i)
                            break
                except Exception as exc:
                    error = str(exc)
            checks[index] = {'hits': hits, 'error': error}
    harness_meshes = {}
    for index, terminal, spec in job.get('harnesses', []):
        import MeshPart
        sys.path.insert(0, job['scripts_dir'])
        from terminations import make_termination
        end = make_termination(dict(terminal, contact_world_mm=terminal['contact_point_mm'],
                                    entry_world_mm=terminal['entry_point_mm']), spec)
        parts = []
        for field, color in [('sleeve_shape', '#42454b'), ('metal_shape', '#bd9778')]:
            mesh = MeshPart.meshFromShape(Shape=end[field], LinearDeflection=0.18,
                                          AngularDeflection=0.6, Relative=False)
            verts, tris = mesh.Topology
            parts.append({'vertices': [[round(n, 4) for n in v] for v in verts],
                          'faces': tris, 'color': color})
        harness_meshes[str(index)] = parts
    return {'harness_meshes': harness_meshes, 'bounds': bounds, 'vertices': [[round(n, 4) for n in (v.x, v.y, v.z)]
                                         for v in vertices], 'faces': faces, 'checks': checks,
            'solid_ready': solid_ready, **({'full_segment_checks': True} if job['rotation'] is not None else {})}

requests = json.loads(''.join(request_chunks) if 'request_chunks' in globals() else sys.stdin.readline())
results = {}
for job in requests:
    try:
        results[job['id']] = read_job(job)
    except Exception as exc:
        results[job['id']] = {'error': str(exc)}
print('\nONTOLOGY_INSPECTOR_RESULT ' + json.dumps(results, allow_nan=False), flush=True)
"""


def step_meshes(jobs, commands, timeout):
    if not jobs or not commands:
        return {}, "已关闭 FreeCAD 网格提取" if not commands else ""
    request = json.dumps(jobs, ensure_ascii=True, allow_nan=False)
    failures = []
    for command, console in commands:
        args = command
        stdin = request + "\n"
        if console:
            chunks = [request[i:i + 1000] for i in range(0, len(request), 1000)]
            stdin = "request_chunks = []\n" + "".join(f"request_chunks.append({chunk!r})\n" for chunk in chunks)
            stdin += "exec(" + repr(FREECAD_WORKER) + ", dict(request_chunks=request_chunks))\nexit()\n"
        else:
            args = [*command, FREECAD_WORKER]
        try:
            env = {**os.environ, "PYTHONDONTWRITEBYTECODE": "1"}
            proc = subprocess.run(args, input=stdin, capture_output=True, text=True,
                                  timeout=timeout, env=env, check=False)
            for line in reversed(proc.stdout.splitlines()):
                if line.startswith(STEP_PREFIX):
                    return json.loads(line[len(STEP_PREFIX):]), ""
            detail = proc.stderr.strip() or proc.stdout.strip()
            if "No module named 'FreeCAD'" in detail:
                detail = "缺少 FreeCAD Python 模块"
            elif "Incompatible processor" in detail:
                detail = "Qt 无法初始化（处理器特性检查失败）"
            failures.append(f"{Path(command[0]).name}: {detail[-180:] or proc.returncode}")
        except (OSError, subprocess.TimeoutExpired) as exc:
            failures.append(str(exc))
    return {}, "FreeCAD 无法运行 · " + " · ".join(failures)


def rotation_matrix(value):
    if value is None:
        return None
    rows = [vector(row) for row in value] if isinstance(value, list) else []
    if len(rows) == 3 and all(row is not None for row in rows):
        a, b, c = rows
        dot = lambda u, v: sum(x*y for x, y in zip(u, v))
        cross = (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
        if (all(abs(dot(u, u) - 1) < 1e-5 for u in rows)
                and all(abs(dot(u, v)) < 1e-5 for u, v in ((a, b), (b, c), (a, c)))
                and dot(cross, c) > 1 - 1e-5):
            return rows
    raise ValueError("STEP local_rotation_matrix 必须为正交右手 3×3 旋转矩阵")


def build_data(asset_root, commands, timeout, deflection, component_id=None):
    library, catalog = load_library(), load_terminations()
    if component_id is not None:
        library = {component_id: library[component_id]}
    metadata, jobs = {}, []
    for cid, component in library.items():
        bounds = component_bounds(component)
        step = component["step"]
        rel = step.get("relative_path") or ""
        path, _ = resolve_asset_path(rel, explicit_root=asset_root)
        prov = component.get("provenance", {})
        expected = prov.get("step_sha256")
        details = {"path": rel, "hash": None, "sha_match": False, "error": None}
        metadata[cid] = (bounds, details)
        if not rel or path is None or not path.is_file():
            details["error"] = "STEP 文件未找到（已检索执行目录与用户素材库）"
            continue
        try:
            details["hash"] = _file_sha256(path)
            details["sha_match"] = bool(expected and expected.lower() == details["hash"])
            rotation = rotation_matrix(step.get("local_rotation_matrix"))
            offset = vector(step.get("local_offset_mm", [0, 0, 0]))
            if offset is None:
                raise ValueError("STEP local_offset_mm 须为三个有限数值")
        except (OSError, ValueError) as exc:
            details["error"] = str(exc)
            continue
        jobs.append({"id": cid, "path": str(path.resolve()), "rotation": rotation,
                     "offset": offset, "deflection": deflection,
                     "scripts_dir": str(Path(__file__).resolve().parent),
                     "harnesses": [(i, t, catalog[t["recommended_termination"]])
                                   for i, t in enumerate(component["terminals"])
                                   if t.get("connection_geometry") == "detachable_harness"],
                     "routes": {str(i): segments for i, t in enumerate(component["terminals"])
                                if (segments := archived_segments(t))}})
    results, backend_error = step_meshes(jobs, commands, timeout)
    components = []
    for cid, component in library.items():
        bounds, details = metadata[cid]
        result = results.get(cid, {})
        mesh = dict(result)
        actual = mesh.get("bounds")
        aligned = actual is not None
        prov = component.get("provenance", {})
        if aligned and component["step"].get("local_rotation_matrix") is not None:
            aligned = all(abs(a - b) <= BOUNDS_TOL for p, q in zip(actual, bounds) for a, b in zip(p, q))
        mesh["aligned"] = aligned
        mesh["verified"] = bool(
            aligned and mesh.get("solid_ready") and details["sha_match"] and prov.get("step_verified") is True
            and prov.get("geometry_source") in ("vendor_step", "vendor_iges", "manual_drawing_step")
            and (prov.get("geometry_source") in ("vendor_step", "vendor_iges") or prov.get("drawing_source"))
        )
        mesh["kind"] = "step" if actual is not None else "fallback"
        mesh["error"] = details["error"] or mesh.get("error") or (backend_error if actual is None else None)
        if actual is not None and not mesh["solid_ready"]:
            mesh["error"] = "STEP 网格可显示，实体未通过有效性检查"
        terminal_data = []
        for index, terminal in enumerate(component["terminals"]):
            category, mate, issues = interface(terminal, catalog)
            face = port_face(terminal, bounds, vector(terminal.get("contact_point_mm")),
                             unit(terminal.get("exit_direction")))
            plug = plug_dimensions(terminal, category, mate, catalog)
            check = route_review(terminal, bounds, mesh, index, face, plug)
            terminal_data.append({"category": category, "mate": mate, "interface_issues": issues,
                                  "face": face, "plug": plug, "check": check})
        plugs = group_plugs(component, terminal_data)
        harness_meshes = mesh.pop("harness_meshes", {})
        for plug in plugs:
            if plug["profile"] == "harness":
                plug["parts"] = harness_meshes.get(str(plug["terminals"][0]), [])
        if mesh["kind"] == "fallback":
            mesh["boxes"] = fallback_boxes(component, bounds, plugs)
        mesh.pop("checks", None)
        components.append({**component, "inspection": {"bounds": bounds, "mesh": mesh,
                           "step_file": details, "terminals": terminal_data, "plugs": plugs,
                           "previews": [f"../previews/{cid}_{view}.png" for view in ("iso", "front")]}})
    return {"version": 1, "components": components, "terminations": catalog}


def render_html(template, data_json, use_bundle):
    pattern = r'(<script type="application/json" id="ontology-data">).*?(</script>)'
    html, n = re.subn(pattern, lambda m: m[1] + data_json + m[2], template, flags=re.S)
    if n != 1:
        raise ValueError("index.html 必须包含唯一 ontology-data 脚本块")
    start, end = "<!-- bundle:begin -->", "<!-- bundle:end -->"
    external = '\n<script src="ontology_bundle.js"></script>\n' if use_bundle else "\n"
    html, n = re.subn(re.escape(start) + ".*?" + re.escape(end),
                      lambda _: start + external + end, html, flags=re.S)
    if n != 1:
        raise ValueError("index.html 必须包含唯一 bundle 标记")
    return html


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset-root", type=Path, default=DEFAULT_ASSET_ROOT)
    backend = parser.add_mutually_exclusive_group()
    backend.add_argument("--freecad-python", help="具有 FreeCAD / Part 模块的 Python 路径")
    backend.add_argument("--freecad-cmd", help="支持 -c 控制台模式的 FreeCAD 命令路径")
    backend.add_argument("--skip-step", action="store_true", help="只使用归档特征子盒")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--inline-only", action="store_true", help="只更新 index.html")
    mode.add_argument("--check", action="store_true", help="打印核查结果，不写文件")
    parser.add_argument("--component", help="配合 --check 只核查指定本体 ID")
    parser.add_argument("--timeout", type=positive_float, default=180.0, help="每个 FreeCAD 子进程超时秒数")
    parser.add_argument("--deflection", type=positive_float, default=0.55, help="STEP 网格弦高误差（mm）")
    args = parser.parse_args(argv)
    if args.component and not args.check:
        parser.error("--component 仅可与 --check 一起使用")
    commands = [] if args.skip_step else freecad_commands(args.freecad_python, args.freecad_cmd)
    try:
        data = build_data(args.asset_root, commands, args.timeout, args.deflection, args.component)
    except KeyError as exc:
        if args.component == exc.args[0]:
            parser.error(f"未找到归档本体 {args.component!r}")
        raise
    if not args.check:
        index_path = INSPECTOR / "index.html"
        json_text = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        # Escape markup inside the JSON script tag, including a literal closing tag.
        data["revision"] = hashlib.sha256(json_text.encode("utf-8")).hexdigest()
        json_text = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
        html = render_html(index_path.read_text(encoding="utf-8"), json_text, not args.inline_only)
        if not args.inline_only:
            (INSPECTOR / "ontology_bundle.js").write_text(
                "window.ONTOLOGY_BUNDLE = " + json_text + ";\n", encoding="utf-8")
        index_path.write_text(html, encoding="utf-8")
    clean = bool(data["components"])
    for component in data["components"]:
        audit = component["inspection"]
        statuses = [row["check"]["status"] for row in audit["terminals"]]
        clean = clean and audit["mesh"]["verified"] and bool(statuses) and all(status == "PASS" for status in statuses)
        detail = f" · {audit['mesh']['error']}" if audit["mesh"].get("error") and args.check else ""
        print(f"{component['id']} · {audit['mesh']['kind']} · "
              f"PASS {statuses.count('PASS')} / FAIL {statuses.count('FAIL')} / 待核 {statuses.count('PENDING')}"
              f"{detail}")
        if args.check:
            for terminal, row in zip(component["terminals"], audit["terminals"]):
                check = row["check"]
                if check["status"] != "PASS":
                    hits = [f"第 {i} 段相交（{'、'.join(dict.fromkeys(sources))}）"
                            for i, (_, _, sources) in enumerate(check["segments"], 1) if sources]
                    print(f"  {terminal['name']} {check['status']} · {' · '.join(hits + check['issues'])}")
    return int(args.check and not clean)


def positive_float(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("必须为有限正数")
    return number


if __name__ == "__main__":
    raise SystemExit(main())
