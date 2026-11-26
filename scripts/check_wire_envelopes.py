"""Solid interference audit for assembled FreeCAD wire envelopes and named obstacles."""
from itertools import combinations, product
import math


def solid_only(shape):
    if shape.ShapeType == "Solid":
        return True
    if shape.ShapeType in {"Compound", "CompSolid"}:
        children = shape.childShapes()
        return bool(children) and all(solid_only(child) for child in children)
    return False


def check_wire_envelopes(wires, obstacles, *, wire_pairs=True, tolerance_mm3=1e-6):
    """Inputs map unique names to assembled PartShapes in the same global frame (mm).
    Return JSON-safe results. Use an insulated wire or full cable envelope.
    The caller selects the obstacles. Boundary contact is outside this volumetric test.
    """
    if not (math.isfinite(tolerance_mm3) and tolerance_mm3 >= 0):
        raise ValueError("Volume tolerance must be finite and nonnegative")
    if not wires or not obstacles or wires.keys() & obstacles.keys():
        raise ValueError("Provide distinct, nonempty wire and obstacle mappings")
    selections = {**wires, **obstacles}
    boxes = {}
    errors = []
    for name, shape in selections.items():
        try:
            if shape.isNull() or not solid_only(shape) or not shape.isValid():
                errors.append(f"{name}: missing or invalid solid geometry")
                continue
            boxes[name] = shape.BoundBox
        except Exception as exc:
            errors.append(f"{name}: {exc}")
    pairs = list(product(wires, obstacles))
    if wire_pairs:
        pairs.extend(combinations(wires, 2))
    intersections = []
    checked = 0
    for a, b in pairs:
        if a not in boxes or b not in boxes:
            continue
        left, right = boxes[a], boxes[b]
        if any(min(getattr(left, k+"Max"), getattr(right, k+"Max")) <=
               max(getattr(left, k+"Min"), getattr(right, k+"Min")) for k in "XYZ"):
            checked += 1
            continue
        try:
            common = selections[a].common(selections[b])
            solids = common.Solids
            # Compounds may contain overlapping core/jacket solids. Count their union once.
            if solids:
                union = solids[0].multiFuse(solids[1:]) if len(solids) > 1 else solids[0]
                volume = union.Volume
                if not math.isfinite(volume) or volume < 0 or not union.isValid():
                    raise ValueError("invalid intersection volume")
                if volume > tolerance_mm3:
                    box = union.BoundBox
                    intersections.append(dict(objects=[a, b], volume_mm3=volume,
                                              bounds_mm=[box.XMin, box.YMin, box.ZMin,
                                                         box.XMax, box.YMax, box.ZMax]))
            checked += 1
        except Exception as exc:
            errors.append(f"{a} / {b}: {exc}")
    return dict(passed=not intersections and not errors, pairs_requested=len(pairs),
                pairs_checked=checked, tolerance_mm3=tolerance_mm3,
                intersections=intersections, errors=errors)
