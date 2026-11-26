"""Cache FreeCAD Part shapes on macOS/Linux; distances are in millimetres.

load_shape preserves the factory frame. cached_duct_segment returns the complete
WDN stock repeat (body and lid) in the horizontal panel frame, +X from the cut
end, centred on Y=0 with its mounting plane at Z=0. Both return a fresh shape.
Cache pairs default to .brep_cache/ in the STEP directory. A shared cache_dir
can hold sources with identical filenames from different directories.
"""

import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time

import FreeCAD as App
import Part

DEFAULT_DUCT = Path(os.environ.get("CABINET_DUCT_STEP", "AutomationDirect/配线槽/WDN-1015G-1/WDN-1015G-1.stp"))


def horizontal_duct(shape):
    """Apply the same placement composition as panel_ducts.cut_stock."""
    vector = App.Vector
    rotation = App.Rotation(vector(0, 0, 1), -90).multiply(App.Rotation(vector(1, 0, 0), 90))
    result = shape.copy()
    result.Placement = App.Placement(vector(), rotation).multiply(result.Placement)
    return result


def _read(path):
    shape = Part.read(str(path))
    if shape.isNull() or not shape.isValid():
        raise ValueError(f"Invalid or empty shape in {path}")
    return shape


def _stamp(path):
    stat = path.stat()
    return {"mtime_ns": stat.st_mtime_ns, "size": stat.st_size}


def _cached(stp_path, cache_dir, variant, transform=None):
    source = Path(stp_path).expanduser().resolve(strict=True)
    directory = Path(cache_dir).expanduser() if cache_dir is not None else source.parent / ".brep_cache"
    directory.mkdir(parents=True, exist_ok=True)
    key = hashlib.sha256(os.fsencode(source)).hexdigest()[:20]
    name = f"{source.stem}-{key}-{variant}"
    brep = directory / (name + ".brep")
    meta = directory / (name + ".meta")

    # Lock a stable inode for the pair, including across atomic replacements.
    fd = os.open(directory, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        for _ in range(3):
            stamp = _stamp(source)
            if brep.is_file() and meta.is_file():
                try:
                    if json.loads(meta.read_text(encoding="utf-8")) == stamp:
                        shape = _read(brep)
                        if _stamp(source) == stamp:
                            return shape
                        continue
                except (OSError, ValueError, RuntimeError, Part.OCCError):
                    pass  # Unreadable metadata or BREP: regenerate from STEP.

            shape = _read(source)
            if transform is not None:
                shape = transform(shape)
            with tempfile.TemporaryDirectory(dir=directory) as tmp:
                staged = Path(tmp) / brep.name
                shape.exportBrep(str(staged))
                if not staged.is_file() or not staged.stat().st_size:
                    raise OSError(f"Failed to write {staged}")
                staged_meta = Path(tmp) / meta.name
                staged_meta.write_text(json.dumps(stamp) + "\n", encoding="utf-8")
                if _stamp(source) != stamp:
                    continue
                meta.unlink(missing_ok=True)
                os.replace(staged, brep)
                os.replace(staged_meta, meta)
                return shape
        raise RuntimeError(f"STEP changed repeatedly during cache access: {source}")
    finally:
        os.close(fd)


def load_shape(stp_path, cache_dir=None):
    """Load the STEP in factory coordinates, using its validated BREP on hits."""
    return _cached(stp_path, cache_dir, "raw")


def cached_duct_segment(stp_path, cache_dir=None):
    """Load the horizontal 100 mm factory duct segment at the panel origin."""
    return _cached(stp_path, cache_dir, "horizontal-v1", horizontal_duct)


def benchmark_or_self_test(stp_path=DEFAULT_DUCT):
    """Check hit/miss I/O, shape equivalence, invalidation and damaged entries."""
    import shutil
    from unittest.mock import patch

    def signature(shape):
        box = shape.BoundBox
        return (box.XMin, box.XMax, box.YMin, box.YMax, box.ZMin, box.ZMax, shape.Volume)

    with tempfile.TemporaryDirectory() as tmp:
        source = Path(shutil.copy2(stp_path, tmp)).resolve()
        cache = Path(tmp) / "cache"

        def timed(loader, expected_suffix):
            with patch.object(Part, "read", wraps=Part.read) as reads:
                start = time.perf_counter()
                shape = loader(source, cache)
                elapsed = time.perf_counter() - start
            actual = [Path(call.args[0]).suffix for call in reads.call_args_list]
            if actual != [expected_suffix]:
                raise AssertionError(f"Expected one {expected_suffix} read, observed {actual}")
            return shape, elapsed

        for loader in (load_shape, cached_duct_segment):
            cold, miss = timed(loader, source.suffix)
            warm, hit = timed(loader, ".brep")
            if not all(math.isclose(a, b, abs_tol=1e-7, rel_tol=1e-10)
                       for a, b in zip(signature(cold), signature(warm))):
                raise AssertionError(f"{loader.__name__}: BoundBox or Volume differs")
            print(f"{loader.__name__}: miss {miss:.4f}s, hit {hit:.4f}s; BoundBox and Volume match")

        stamp = source.stat()
        os.utime(source, ns=(stamp.st_atime_ns, stamp.st_mtime_ns + 2_000_000_000))
        timed(load_shape, source.suffix)
        timestamp = source.stat().st_mtime_ns
        with source.open("ab") as stream:
            stream.write(b"\n")
        os.utime(source, ns=(stamp.st_atime_ns, timestamp))
        timed(load_shape, source.suffix)
        timed(cached_duct_segment, source.suffix)
        # Simulate a truncated cache entry with matching source metadata.
        damaged = next(cache.glob("*-raw.brep"))
        damaged.write_bytes(b"")
        with patch.object(Part, "read", wraps=Part.read) as reads:
            load_shape(source, cache)
        if [Path(call.args[0]) for call in reads.call_args_list] != [damaged, source]:
            raise AssertionError("Damaged BREP did not trigger STEP recovery")
        timed(load_shape, ".brep")
    print("PASS: mtime and size invalidation, damaged BREP recovery")


if __name__ == "__main__" or (len(sys.argv) > 1 and Path(sys.argv[1]).resolve() == Path(__file__).resolve()):
    try:
        benchmark_or_self_test()
    except Exception as exc:
        raise SystemExit(f"Cache self-test failed: {exc}") from exc
