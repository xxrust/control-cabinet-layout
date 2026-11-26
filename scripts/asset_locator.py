#!/usr/bin/env python3
"""Deterministic 3D CAD asset locator with local user material library persistence.

Lookup priority:
  1. Explicit --asset-root (if supplied by caller)
  2. Execution directory (current working directory / project workspace)
  3. User-configured local material libraries (persisted in ~/.config/control-cabinet-layout/asset_library.json)
  4. CABINET_ASSET_ROOT environment variable (if set)

Only after execution directory + user libraries all report NOT_FOUND should an agent search the web.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
from pathlib import Path
from typing import Any

DEFAULT_CONFIG_PATH = Path.home() / ".config" / "control-cabinet-layout" / "asset_library.json"
DEFAULT_EXTENSIONS = (".step", ".stp", ".iges", ".igs")
SKIP_DIRS = {".git", ".brep_cache", "__pycache__", "node_modules", ".venv", ".ruff_cache", "_异常配置隔离"}


def get_config_path(config_path: Path | None = None) -> Path:
    if config_path is not None:
        return Path(config_path).expanduser()
    env_cfg = os.environ.get("CABINET_ASSET_CONFIG")
    if env_cfg:
        return Path(env_cfg).expanduser()
    return DEFAULT_CONFIG_PATH


def load_user_libraries(config_path: Path | None = None) -> list[Path]:
    cfg = get_config_path(config_path)
    if not cfg.is_file():
        return []
    try:
        data = json.loads(cfg.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return []
    raw = data.get("user_libraries", []) if isinstance(data, dict) else []
    out: list[Path] = []
    seen: set[Path] = set()
    for item in raw:
        if not isinstance(item, str) or not item.strip():
            continue
        p = Path(item).expanduser().resolve()
        if p not in seen:
            seen.add(p)
            out.append(p)
    return out


def save_user_libraries(paths: list[Path | str], config_path: Path | None = None) -> Path:
    cfg = get_config_path(config_path)
    cfg.parent.mkdir(parents=True, exist_ok=True)
    cleaned: list[str] = []
    seen: set[str] = set()
    for p in paths:
        rp = str(Path(p).expanduser().resolve())
        if rp not in seen:
            seen.add(rp)
            cleaned.append(rp)
    payload = {"version": 1, "user_libraries": cleaned}
    cfg.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return cfg


def add_user_libraries(paths: list[Path | str], config_path: Path | None = None) -> list[Path]:
    current = load_user_libraries(config_path)
    combined = [*current, *(Path(p).expanduser().resolve() for p in paths)]
    save_user_libraries(combined, config_path)
    return load_user_libraries(config_path)


def remove_user_libraries(paths: list[Path | str], config_path: Path | None = None) -> list[Path]:
    to_remove = {Path(p).expanduser().resolve() for p in paths}
    remaining = [p for p in load_user_libraries(config_path) if p not in to_remove]
    save_user_libraries(remaining, config_path)
    return remaining


def search_roots(
    *,
    cwd: Path | str | None = None,
    explicit_root: Path | str | None = None,
    config_path: Path | None = None,
) -> list[tuple[str, Path]]:
    """Return ordered (source, Path) search roots: explicit -> cwd -> user_libraries -> env."""
    candidates: list[tuple[str, Path]] = []
    if explicit_root is not None:
        candidates.append(("explicit", Path(explicit_root).expanduser().resolve()))
    exec_dir = Path(cwd).expanduser().resolve() if cwd is not None else Path.cwd().resolve()
    candidates.append(("cwd", exec_dir))
    for lib in load_user_libraries(config_path):
        candidates.append(("user_library", lib))
    env_root = os.environ.get("CABINET_ASSET_ROOT", "").strip()
    if env_root:
        candidates.append(("env", Path(env_root).expanduser().resolve()))

    ordered: list[tuple[str, Path]] = []
    seen: set[Path] = set()
    for src, path in candidates:
        if path not in seen:
            seen.add(path)
            ordered.append((src, path))
    return ordered


def resolve_asset_path(
    rel_path: str | Path,
    *,
    cwd: Path | str | None = None,
    explicit_root: Path | str | None = None,
    config_path: Path | None = None,
) -> tuple[Path | None, str]:
    """Resolve an ontology relative_path across execution dir and user libraries in priority order."""
    raw = str(rel_path).strip()
    if not raw or raw.startswith("parametric:"):
        return None, "missing"
    p = Path(raw).expanduser()
    if p.is_absolute():
        return (p, "absolute") if p.is_file() else (None, "missing")
    for src, root in search_roots(cwd=cwd, explicit_root=explicit_root, config_path=config_path):
        cand = root / p
        if cand.is_file():
            return cand, src
    return None, "missing"


def _norm_token(text: str) -> str:
    return re.sub(r"[^0-9a-z\u4e00-\u9fff]+", "", text.lower())


def _sibling_cpoints(step_path: Path) -> tuple[str | None, int | None]:
    cp_file = step_path.with_name("cpoints.json")
    if not cp_file.is_file():
        return None, None
    try:
        data = json.loads(cp_file.read_text(encoding="utf-8-sig"))
        cps = data.get("cpoints") if isinstance(data, dict) else None
        return str(cp_file), (len(cps) if isinstance(cps, list) else None)
    except (OSError, json.JSONDecodeError):
        return str(cp_file), None


def _sibling_ontology(step_path: Path) -> tuple[str | None, str | None]:
    ont_file = step_path.with_name("ontology.json")
    if not ont_file.is_file():
        return None, None
    try:
        data = json.loads(ont_file.read_text(encoding="utf-8"))
        cid = data.get("id") if isinstance(data, dict) else None
        return str(ont_file), (str(cid) if cid else None)
    except (OSError, json.JSONDecodeError):
        return str(ont_file), None


def find_3d_assets(
    query: str,
    *,
    cwd: Path | str | None = None,
    explicit_root: Path | str | None = None,
    config_path: Path | None = None,
    extensions: tuple[str, ...] = DEFAULT_EXTENSIONS,
) -> dict[str, Any]:
    """Deterministically scan execution directory first, then local user libraries, for 3D CAD assets."""
    q_norm = _norm_token(query)
    if not q_norm:
        raise ValueError("Query must contain at least one alphanumeric character")
    exts = {e.lower() for e in extensions}
    roots = search_roots(cwd=cwd, explicit_root=explicit_root, config_path=config_path)
    user_libs = load_user_libraries(config_path)

    searched: list[dict[str, Any]] = []
    matches: list[dict[str, Any]] = []
    seen_files: set[Path] = set()

    for src, root in roots:
        exists = root.is_dir()
        searched.append({"source": src, "root": str(root), "exists": exists})
        if not exists:
            continue
        root_hits: list[Path] = []
        for dirpath, dirnames, filenames in os.walk(root):
            dirnames[:] = sorted(d for d in dirnames if d not in SKIP_DIRS)
            for fname in sorted(filenames):
                if Path(fname).suffix.lower() not in exts:
                    continue
                full = (Path(dirpath) / fname).resolve()
                if full in seen_files:
                    continue
                rel_str = str(full.relative_to(root))
                if q_norm in _norm_token(fname) or q_norm in _norm_token(rel_str):
                    seen_files.add(full)
                    root_hits.append(full)
        # Prefer exact stem match before broader path matches within the same priority root.
        root_hits.sort(
            key=lambda fp: (
                0 if _norm_token(fp.stem) == q_norm else (1 if q_norm in _norm_token(fp.stem) else 2),
                len(str(fp.relative_to(root))),
                str(fp),
            )
        )
        for fp in root_hits:
            cp_path, cp_count = _sibling_cpoints(fp)
            ont_path, comp_id = _sibling_ontology(fp)
            entry: dict[str, Any] = {
                "path": str(fp),
                "relative_path": str(fp.relative_to(root)),
                "source": src,
                "root": str(root),
            }
            if cp_path is not None:
                entry["cpoints_path"] = cp_path
                if cp_count is not None:
                    entry["cpoint_count"] = cp_count
            if ont_path is not None:
                entry["ontology_path"] = ont_path
                if comp_id is not None:
                    entry["component_id"] = comp_id
            matches.append(entry)

    found = bool(matches)
    needs_cfg = (not found) and (not user_libs)
    needs_web = (not found) and bool(user_libs)
    return {
        "query": query,
        "status": "FOUND" if found else "NOT_FOUND",
        "matches": matches,
        "searched_roots": searched,
        "user_libraries": [str(p) for p in user_libs],
        "config_path": str(get_config_path(config_path)),
        "needs_user_library_config": needs_cfg,
        "needs_web_search": needs_web,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Deterministic 3D CAD asset locator and local library registry")
    parser.add_argument("--config", type=Path, default=None, help="Override local asset_library.json config path")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_set = sub.add_parser("set-library", help="Replace locally recorded user material library path(s)")
    p_set.add_argument("paths", nargs="+", type=Path)

    p_add = sub.add_parser("add-library", help="Add user material library path(s) to local record")
    p_add.add_argument("paths", nargs="+", type=Path)

    p_rm = sub.add_parser("remove-library", help="Remove user material library path(s) from local record")
    p_rm.add_argument("paths", nargs="+", type=Path)

    sub.add_parser("list-libraries", help="Show locally recorded user material library paths")

    p_find = sub.add_parser("find", help="Search 3D assets (priority: cwd -> user libraries)")
    p_find.add_argument("query", help="Part number or model keyword (e.g. KV-NC32T, A9F74216)")
    p_find.add_argument("--cwd", type=Path, default=None, help="Execution directory to scan first")
    p_find.add_argument("--asset-root", type=Path, default=None, help="Optional explicit root")

    p_res = sub.add_parser("resolve", help="Resolve an ontology relative_path across priority roots")
    p_res.add_argument("relative_path")
    p_res.add_argument("--cwd", type=Path, default=None)
    p_res.add_argument("--asset-root", type=Path, default=None)

    args = parser.parse_args(argv)

    if args.cmd == "set-library":
        cfg = save_user_libraries(args.paths, args.config)
        print(json.dumps({"config_path": str(cfg), "user_libraries": [str(p) for p in load_user_libraries(args.config)]}, ensure_ascii=False, indent=2))
        return 0

    if args.cmd == "add-library":
        libs = add_user_libraries(args.paths, args.config)
        print(json.dumps({"config_path": str(get_config_path(args.config)), "user_libraries": [str(p) for p in libs]}, ensure_ascii=False, indent=2))
        return 0

    if args.cmd == "remove-library":
        libs = remove_user_libraries(args.paths, args.config)
        print(json.dumps({"config_path": str(get_config_path(args.config)), "user_libraries": [str(p) for p in libs]}, ensure_ascii=False, indent=2))
        return 0

    if args.cmd == "list-libraries":
        libs = load_user_libraries(args.config)
        print(json.dumps({"config_path": str(get_config_path(args.config)), "user_libraries": [str(p) for p in libs]}, ensure_ascii=False, indent=2))
        return 0

    if args.cmd == "find":
        res = find_3d_assets(args.query, cwd=args.cwd, explicit_root=args.asset_root, config_path=args.config)
        print(json.dumps(res, ensure_ascii=False, indent=2))
        return 0 if res["status"] == "FOUND" else 1

    if args.cmd == "resolve":
        path, src = resolve_asset_path(args.relative_path, cwd=args.cwd, explicit_root=args.asset_root, config_path=args.config)
        print(json.dumps({"relative_path": args.relative_path, "resolved": str(path) if path else None, "source": src}, ensure_ascii=False, indent=2))
        return 0 if path is not None else 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
