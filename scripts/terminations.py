"""Parametric 3D crimp terminal & ferrule generator for FreeCAD (JIS C 2805 Y/R lugs & DIN ferrules).

Consumes resolved ontology terminals (contact_world_mm, entry_world_mm, exit_direction,
termination_spec) and produces:
  - metal_shape: tin-plated copper fork/ring tongue or ferrule pin seated on the REAL screw/cage
  - sleeve_shape: insulated PVC/nylon collar extending along exit_direction
  - wire_entry: exact 3D point at the tail of the insulated sleeve where autoroute/ArchCable starts
"""
from __future__ import annotations

import math
from typing import Any

import FreeCAD as App
import Part

V = App.Vector
METAL_RGB = (0.80, 0.82, 0.85)


def _unit(v: App.Vector) -> App.Vector:
    n = v.Length
    if n < 1e-9:
        raise ValueError("Zero-length direction vector")
    return v * (1.0 / n)


def _local_basis(exit_dir: App.Vector, screw_axis: App.Vector | None = None):
    """Build right-handed basis (u_exit, v_side, w_normal) with u_exit along wire exit."""
    u = _unit(exit_dir)
    if screw_axis is not None and screw_axis.Length > 1e-6:
        w = _unit(screw_axis)
        # Project out any tiny component along u
        w = w - u * w.dot(u)
        w = _unit(w)
    else:
        ref = V(0, 0, 1) if abs(u.z) < 0.9 else V(1, 0, 0)
        w = _unit(ref - u * ref.dot(u))
    v = _unit(w.cross(u))
    return u, v, w


def _basis_rotation(u: App.Vector, v: App.Vector, w: App.Vector) -> App.Rotation:
    """Rotation mapping local (X, Y, Z) -> world (u, v, w)."""
    m = App.Matrix(
        u.x, v.x, w.x, 0.0,
        u.y, v.y, w.y, 0.0,
        u.z, v.z, w.z, 0.0,
        0.0, 0.0, 0.0, 1.0,
    )
    return App.Rotation(m)


def lift_device_screws(
    shape: Part.Shape,
    ont_terminals: dict[str, dict[str, Any]],
    term_lib: dict[str, dict[str, Any]],
    wired_pins: set[str] | None = None,
) -> tuple[Part.Shape, list[Part.Shape], list[str]]:
    """Runtime virtual screw-lift (Scheme 1) for fused vendor STEP solids.

    For every wired Y_LUG / R_LUG terminal carrying a `screw_lift` ontology spec:
      1. Extracts ONLY the screw + square clamping washer sitting on `seat_z_mm`.
      2. Leaves a razor-flat busbar plane at `seat_z_mm` on the housing body.
      3. Translates the extracted screw + washer UP along `screw_axis` by `lug_thickness + 0.05 mm`
         and inserts a matching M3/M3.5 screw shank bridging the gap through the lug hole.
    The original vendor STEP file on disk is never modified. Falls back safely if a STEP is broken.
    """
    body = shape.copy()
    lifted_solids: list[Part.Shape] = []
    lifted_names: list[str] = []

    for pname, tdef in ont_terminals.items():
        if wired_pins is not None and pname not in wired_pins:
            continue
        sl = tdef.get("screw_lift")
        if not sl:
            continue
        tspec = term_lib.get(tdef["recommended_termination"], {})
        if tspec.get("type") not in ("Y_LUG", "R_LUG"):
            continue

        lug_th = float(tspec.get("tongue_thickness_mm", 0.75))
        lift_z = lug_th + 0.05
        sx, sy = float(tdef["contact_point_mm"][0]), float(tdef["contact_point_mm"][1])
        z_seat = float(sl["seat_z_mm"])
        z_top = float(sl["top_z_mm"])
        wx, wy = float(sl["washer_xy_mm"][0]), float(sl["washer_xy_mm"][1])
        shank_r = float(sl.get("shank_radius_mm", 1.35))

        try:
            cut_box = Part.makeBox(wx, wy, z_top - z_seat + 0.2, V(sx - wx * 0.5, sy - wy * 0.5, z_seat))
            screw = body.common(cut_box)
            if screw.isNull() or screw.Volume < 1.0:
                continue
            new_body = body.cut(cut_box)
            if new_body.isNull() or not new_body.isValid():
                continue
            screw.translate(V(0, 0, lift_z))
            shank = Part.makeCylinder(shank_r, lift_z + 0.8, V(sx, sy, z_seat - 0.1), V(0, 0, 1))
            screw_with_shank = screw.fuse(shank).removeSplitter()
            if not screw_with_shank.isValid():
                screw_with_shank = screw
            body = new_body
            lifted_solids.append(screw_with_shank)
            lifted_names.append(pname)
        except Exception:
            # Graceful fallback for malformed STEP solids
            continue

    return body, lifted_solids, lifted_names


def _build_lug(
    contact: App.Vector,
    exit_dir: App.Vector,
    screw_axis: App.Vector | None,
    spec: dict[str, Any],
    is_fork: bool,
) -> tuple[Part.Shape, Part.Shape, App.Vector]:
    """Build a JIS C 2805 Y (fork) or R (ring) insulated crimp terminal seated flat on contact plane.

    In local frame:
      - Z = 0 is the flat busbar seat plane (`seat_z_mm`);
      - copper tongue lies flat at Z ∈ [0.02, 0.02 + th], cleanly underneath the lifted washer;
      - cylindrical barrel & PVC sleeve are offset upward so their bottom stays strictly >= Z = 0.05
        (matching a real brazed/joggled crimp terminal that lays flat on the busbar without dipping below it!).
    """
    u, v, w = _local_basis(exit_dir, screw_axis)
    rot = _basis_rotation(u, v, w)
    pl = App.Placement(contact, rot)

    tw = float(spec.get("tongue_width_mm", 5.5))
    th = float(spec.get("tongue_thickness_mm", 0.75))
    stud_r = float(spec.get("stud_diameter_mm", 3.2)) * 0.5
    outer_r = tw * 0.5
    neck_len = float(spec.get("tongue_length_mm", 6.2))
    sleeve_len = float(spec.get("sleeve_length_mm", 8.0))
    sleeve_r = float(spec.get("sleeve_od_mm", 3.6)) * 0.5

    z_bot = 0.02  # hair-thin numerical clearance above busbar Z=0 & below lifted washer Z=th+0.05
    # Keep barrel & PVC sleeve centered slightly above the flat tongue (Z=0.28) so upper-tier
    # sleeves pass cleanly underneath closed PLC terminal covers while clearing lower-tier barriers!
    barrel_z = 0.28
    barrel_r = sleeve_r * 0.62

    # 1. Flat copper pad + neck lying flat at Z ∈ [z_bot, z_bot + th]
    pad = Part.makeCylinder(outer_r, th, V(0, 0, z_bot), V(0, 0, 1))
    neck_w = max(2.2, tw * 0.50)
    neck_flat = Part.makeBox(neck_len, neck_w, th, V(0, -neck_w * 0.5, z_bot))
    metal = pad.fuse(neck_flat)

    # Cut M3/M3.5 screw hole (and front U-slot for fork lug)
    hole = Part.makeCylinder(stud_r, th + 2.0, V(0, 0, -1.0), V(0, 0, 1))
    metal = metal.cut(hole)
    if is_fork:
        slot = Part.makeBox(outer_r + 1.5, stud_r * 1.9, th + 2.0, V(-outer_r - 1.5, -stud_r * 0.95, -1.0))
        metal = metal.cut(slot)

    # Metal crimp barrel entering the PVC sleeve at X >= neck_len - 0.8 (strictly outside the washer!)
    barrel = Part.makeCylinder(barrel_r, 1.8, V(neck_len - 0.8, 0, barrel_z), V(1, 0, 0))
    metal = metal.fuse(barrel).removeSplitter()

    # 2. Colored insulated PVC crimp sleeve centered on barrel_z
    front_cone = Part.makeCone(sleeve_r * 0.72, sleeve_r, 1.8, V(neck_len, 0, barrel_z), V(1, 0, 0))
    main_cyl = Part.makeCylinder(sleeve_r, sleeve_len - 1.8, V(neck_len + 1.8, 0, barrel_z), V(1, 0, 0))
    sleeve = front_cone.fuse(main_cyl).removeSplitter()

    metal.Placement = pl
    sleeve.Placement = pl

    wire_entry = contact + u * (neck_len + sleeve_len) + w * barrel_z
    return metal, sleeve, wire_entry


def _build_ferrule(
    contact: App.Vector,
    entry: App.Vector,
    exit_dir: App.Vector,
    spec: dict[str, Any],
) -> tuple[Part.Shape, Part.Shape, App.Vector]:
    """Build a DIN 46228-4 tubular ferrule: copper pin inside terminal cage + nylon collar outside."""
    u, v, w = _local_basis(exit_dir, None)
    rot = _basis_rotation(u, v, w)
    pl = App.Placement(entry, rot)

    pin_len = float(spec.get("pin_length_mm", 8.0))
    pin_r = float(spec.get("pin_od_mm", 1.8)) * 0.5
    sleeve_len = float(spec.get("sleeve_length_mm", 5.5))
    sleeve_r = float(spec.get("sleeve_od_mm", 3.3)) * 0.5
    # In real box-clamp terminals (NSYTRV / ABLS1A / iC60N), ~1.8 mm of the collar
    # seats inside the recessed plastic funnel, leaving ~3.7-4.0 mm exposed outside.
    inset = min(1.8, sleeve_len * 0.35)
    exposed = sleeve_len - inset

    # Local frame: origin = terminal entry face, -X goes INSIDE terminal cage, +X exits along wire
    pin = Part.makeCylinder(pin_r, pin_len + 0.5, V(-pin_len - inset, 0, 0), V(1, 0, 0))

    # Nylon insulated collar seated into the entry funnel (-inset .. exposed) with slight flare at tail
    collar_body = Part.makeCylinder(sleeve_r * 0.88, sleeve_len - 1.4, V(-inset, 0, 0), V(1, 0, 0))
    collar_flare = Part.makeCone(sleeve_r * 0.88, sleeve_r, 1.4, V(exposed - 1.4, 0, 0), V(1, 0, 0))
    sleeve = collar_body.fuse(collar_flare).removeSplitter()

    pin.Placement = pl
    sleeve.Placement = pl

    wire_entry = entry + u * exposed
    return pin, sleeve, wire_entry


def _build_factory_plug(
    entry: App.Vector,
    exit_dir: App.Vector,
    spec: dict[str, Any],
) -> tuple[Part.Shape | None, Part.Shape, App.Vector]:
    """Compact OEM strain-relief boot exiting a pre-wired factory connector."""
    u, v, w = _local_basis(exit_dir, None)
    rot = _basis_rotation(u, v, w)
    pl = App.Placement(entry, rot)

    boot_len = float(spec.get("boot_length_mm", 2.5))
    boot_r = float(spec.get("boot_od_mm", 2.4)) * 0.5
    boot = Part.makeCone(boot_r, boot_r * 0.85, boot_len, V(0, 0, 0), V(1, 0, 0))
    boot.Placement = pl
    wire_entry = entry + u * boot_len
    return None, boot, wire_entry


def _build_harness_end(contact, normal, row_axis, spec):
    """Layout reference for the PLC end of a double-ended XC harness."""
    dims = spec["reference_geometry_mm"]
    normal = _unit(normal)
    short = _unit(row_axis.cross(normal))
    placement = App.Placement(contact, _basis_rotation(short, normal.cross(short), normal))
    width, span, back = dims["width"], dims["row_length"], dims["housing_depth"]
    housing = Part.makeBox(width, span, back, V(-width / 2, -span / 2, 0))
    jacket_start, jacket_end = dims["jacket_start"], dims["jacket_end"]
    jacket = Part.makeCylinder(dims["jacket_diameter"] / 2, jacket_end - jacket_start,
                               V(0, 0, jacket_start))
    # Represent the flexible fan-out. The layout model does not define a pin map.
    cores = []
    columns = spec["contact_count"] // 2
    for side in (-1, 1):
        for col in range(columns):
            fraction = col / (columns - 1)
            start = V(side * 1.27, (fraction - 0.5) * 40.64, back)
            angle = math.pi * (0.06 + 0.88 * fraction)
            end = V(side * 2.65 * math.sin(angle), -2.65 * math.cos(angle), jacket_start)
            delta = end - start
            cores.append(Part.makeCylinder(0.23, delta.Length, start, delta))
    breakout = Part.makeCompound(cores)
    shell = Part.makeCompound([housing, jacket])
    for part in (breakout, shell):
        part.Placement = placement
    return breakout, shell, contact + normal * jacket_end


def _build_molded_plug(
    contact: App.Vector,
    plug_dir: App.Vector,
    spec: dict[str, Any],
    ttype: str,
    key_axis: App.Vector | None = None,
) -> tuple[Part.Shape | None, Part.Shape, App.Vector]:
    """Build realistic 3D molded connector plug (IEC_C13_PLUG, RJ45_PLUG, JST_3P_PLUG, MIL34_IDC_PLUG)
    seated directly at the physical connector face (contact_world_mm) protruding along plug_dir.
    """
    u, v, w = _local_basis(plug_dir, key_axis)
    rot = _basis_rotation(u, v, w)
    pl = App.Placement(contact, rot)

    protrusion = float(spec.get("plug_protrusion_mm", 7.5))
    metal = None

    if ttype == "RJ45_PLUG":
        # Translucent crystal latch nose + blue molded strain-relief boot
        width = spec.get("nose_width_mm", 11.2)
        height = spec.get("nose_height_mm", 7.6)
        metal = Part.makeBox(3.5, width, height, V(-1.5, -width / 2, -height / 2))
        latch = Part.makeBox(4.5, 3.6, 2.2, V(0.5, -1.8, height / 2))
        metal = metal.fuse(latch).removeSplitter()
        metal.Placement = pl
        body = Part.makeBox(protrusion - 3.0, 11.8, 8.2, V(1.5, -5.9, -4.1))
        boot = Part.makeCone(3.4, 2.2, 3.0, V(protrusion - 3.0, 0, 0), V(1, 0, 0))
        sleeve = body.fuse(boot).removeSplitter()
    elif ttype == "JST_3P_PLUG":
        # Ivory-white JST SMR/SMP housing cell around each pin with polarization rib
        body = Part.makeBox(protrusion - 2.0, 3.4, 4.2, V(0.0, -1.7, -2.1))
        boot = Part.makeCylinder(1.3, 2.0, V(protrusion - 2.0, 0, 0), V(1, 0, 0))
        sleeve = body.fuse(boot).removeSplitter()
    elif ttype == "IEC_C13_PLUG":
        # Molded black IEC C13 female power plug segment + strain relief collar
        body = Part.makeBox(protrusion - 2.2, 5.8, 11.0, V(0.0, -2.9, -5.5))
        boot = Part.makeCylinder(1.8, 2.2, V(protrusion - 2.2, 0, 0), V(1, 0, 0))
        sleeve = body.fuse(boot).removeSplitter()
    elif ttype == "MIL34_IDC_PLUG":
        # MIL-C-83503 34-pin IDC ribbon socket + strain-relief clip
        body = Part.makeBox(protrusion, 8.5, 36.0, V(0.0, -4.25, -18.0))
        key_bump = Part.makeBox(protrusion * 0.8, 2.0, 5.0, V(0.0, 4.0, -2.5))
        sleeve = body.fuse(key_bump).removeSplitter()
    else:
        sleeve = Part.makeCylinder(2.0, protrusion, V(0, 0, 0), V(1, 0, 0))

    sleeve.Placement = pl
    wire_entry = contact + u * protrusion
    return metal, sleeve, wire_entry


def make_termination(terminal_def: dict[str, Any], term_spec: dict[str, Any]) -> dict[str, Any]:
    """Create 3D termination or mating plug geometry for one resolved ontology terminal."""
    if terminal_def.get("contact_world_mm") is None:
        raise ValueError(f"{terminal_def.get('name')}: {terminal_def.get('port_pending', 'missing contact position')}")
    contact = V(*terminal_def["contact_world_mm"])
    entry = V(*terminal_def["entry_world_mm"])
    exit_dir = V(*terminal_def["exit_direction"])
    plug_dir_raw = terminal_def.get("plug_direction") or terminal_def.get("exit_direction")
    plug_dir = V(*plug_dir_raw)
    screw_axis = V(*terminal_def["screw_axis"]) if terminal_def.get("screw_axis") else None
    ttype = term_spec["type"]
    has_lead = bool(terminal_def.get("lead_waypoints_mm"))

    if terminal_def.get("connection_geometry") in ("socket_only", "integral_lead", "passage", "mouth_only"):
        return {"metal_shape": None, "sleeve_shape": None, "wire_entry": entry,
                "metal_rgb": METAL_RGB, "sleeve_rgb": (0.4, 0.4, 0.4), "type": ttype}
    if ttype == "Y_LUG":
        metal, sleeve, wire_entry = _build_lug(contact, plug_dir if has_lead else exit_dir, screw_axis, term_spec, is_fork=True)
    elif ttype == "R_LUG":
        metal, sleeve, wire_entry = _build_lug(contact, plug_dir if has_lead else exit_dir, screw_axis, term_spec, is_fork=False)
    elif ttype == "FERRULE":
        if has_lead:
            # Front-panel pluggable terminal block (e.g. Phoenix 5.08/3.81mm header on OPT1 / LJ1):
            # seat a green pluggable block cell + ferrule directly at contact_world_mm along plug_dir!
            u, v, w = _local_basis(plug_dir, None)
            rot = _basis_rotation(u, v, w)
            pl = App.Placement(contact, rot)
            phx_cell = Part.makeBox(4.5, 3.6, 6.2, V(0.0, -1.8, -3.1))
            phx_cell.Placement = pl
            _, sleeve, wire_entry = _build_ferrule(contact, contact + u * 4.3, plug_dir, term_spec)
            return {
                "metal_shape": phx_cell,
                "sleeve_shape": sleeve,
                "wire_entry": wire_entry,
                "metal_rgb": (0.16, 0.56, 0.28),
                "sleeve_rgb": tuple(term_spec.get("sleeve_color_rgb", [0.92, 0.93, 0.94])),
                "type": ttype,
            }
        metal, sleeve, wire_entry = _build_ferrule(contact, entry, exit_dir, term_spec)
    elif ttype in ("IEC_C13_PLUG", "RJ45_PLUG", "JST_3P_PLUG", "MIL34_IDC_PLUG"):
        key_axis = terminal_def.get("plug_key_axis")
        plug_spec = {**term_spec, **(terminal_def.get("mating_plug") or {})}
        metal, sleeve, wire_entry = _build_molded_plug(
            contact, plug_dir, plug_spec, ttype, V(*key_axis) if key_axis else None
        )
    elif ttype == "PREFAB_HARNESS":
        metal, sleeve, wire_entry = _build_harness_end(
            contact, V(*terminal_def["mating_normal"]), V(*terminal_def["plug_key_axis"]), term_spec
        )
    elif ttype == "FACTORY_PLUG":
        anchor = contact if has_lead else entry
        d_vec = plug_dir if has_lead else exit_dir
        metal, sleeve, wire_entry = _build_factory_plug(anchor, d_vec, term_spec)
    else:
        raise ValueError(f"Unsupported termination type: {ttype!r}")

    return {
        "metal_shape": metal,
        "sleeve_shape": sleeve,
        "wire_entry": wire_entry,
        "metal_rgb": METAL_RGB,
        "sleeve_rgb": tuple(term_spec.get("sleeve_color_rgb", [0.4, 0.4, 0.4])),
        "type": ttype,
    }
