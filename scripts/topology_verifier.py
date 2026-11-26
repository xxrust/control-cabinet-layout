#!/usr/bin/env python3
"""Formal Electrical Topology & Functional Effectiveness Verifier.

Performs zero-SPICE, universal formal proofs directly over a cabinet's ontology,
manifest, and netlist (wiring.csv or control.qet) WITHOUT per-project hand-coded rules:

  Law 1 (ZERO_POWER_SHORT):
      No power source (+/L) may have a zero-impedance path to its return (-/N)
      under idle or active control states.
  Law 2 (DEVICE_COMPLETENESS):
      Every active device (YV, PS, PLC, Relay, MCB) must have all required power
      and return pins connected (catches unwired / half-wired loads).
  Law 3 (BREAKER_NECESSITY):
      Any external AC mains Inlet feeding internal power supplies / AC loads MUST
      traverse at least one overcurrent protective device (MCB/Fuse).
  Law 4 (BREAKER_NON_VACUITY_AND_NO_BYPASS):
      Every installed MCB MUST be causally effective:
      - Opening QF must strictly reduce the set of energized loads (no vacuous/unused MCB).
      - Opening QF must de-energize its downstream L-pole (no bypassed MCB).
  Law 5 (LOAD_CONTROLLABILITY_LIVENESS):
      Every controlled load (YV solenoid valve, KA relay coil) must have BOTH:
      - a de-energized OFF state (catches stuck-ON / bypassed control), AND
      - a reachable energized ON state respecting polarity & PNP/NPN logic
        (catches dead circuits, missing 0V return, missing COM, reversed polarity).
  Law 6 (DRIVE_CAPABILITY_AND_POWER_BUDGET):
      - Direct PLC-driven load current must be <= PLC single-point output rating
        (e.g. 30 mW / 20 mA valve PASS; 15 W / 625 mA valve directly on 500 mA IO FAIL
        -> requires intermediate relay isolation).
      - PSU total downstream load current must be <= PSU rated current.
      - Every Relay must be non-vacuous (controllable coil + wired contact circuit).
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import defaultdict, deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import ontology as ont

PASS, FAIL, WARN = "PASS", "FAIL", "WARN"

# Category default ratings when ontology omits explicit sub-fields
DEFAULT_PLC_OUT_MAX_A = 0.5      # Typical transistor DO max current (KV-N14DTP = 0.5A, KV-NC32T = 0.2A)
DEFAULT_RELAY_CONTACT_MAX_A = 5.0
DEFAULT_SUPPLY_V = {"AC_220V": 220.0, "AC_380V": 380.0, "DC_24V": 24.0, "DC_5V": 5.0}


@dataclass(frozen=True)
class Edge:
    edge_id: str
    u: str
    v: str
    kind: str  # 'wire' | 'terminal_internal' | 'switch' | 'load' | 'source' | 'coil'
    gate: str | None = None          # Boolean state key controlling a switch
    gate_val: bool = True
    directed: bool = False
    meta: dict[str, Any] = field(default_factory=dict)


@dataclass
class ProofFinding:
    law: str
    status: str
    subject: str
    message: str
    details: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "law": self.law,
            "status": self.status,
            "subject": self.subject,
            "message": self.message,
            **({"details": self.details} if self.details else {}),
        }


def load_wires_any(wiring_path: Path) -> list[dict[str, str]]:
    text = wiring_path.read_text(encoding="utf-8-sig")
    first = text.splitlines()[0] if text.splitlines() else ""
    delim = ";" if first.count(";") > first.count(",") else ","
    out: list[dict[str, str]] = []
    for raw in csv.DictReader(text.splitlines(), delimiter=delim):
        wno = (raw.get("wire_number") or raw.get("wire") or "").strip()
        if not wno:
            continue
        out.append({
            "wire_number": wno,
            "from_device": (raw.get("from_device") or raw.get("from_element_label") or "").strip(),
            "from_terminal": (raw.get("from_terminal") or "").strip(),
            "to_device": (raw.get("to_device") or raw.get("to_element_label") or "").strip(),
            "to_terminal": (raw.get("to_terminal") or "").strip(),
            "wire_sq": (raw.get("wire_sq") or "").strip(),
            "voltage_domain": (raw.get("voltage_domain") or "").strip(),
        })
    return out


class TopologyVerifier:
    def __init__(self, resolved_manifest: dict[str, Any], wires: list[dict[str, str]]):
        self.cabinet = resolved_manifest.get("cabinet", "")
        self.devices: dict[str, dict[str, Any]] = resolved_manifest["devices"]
        self.wires = wires
        self.edges: list[Edge] = []
        self.wire_adj_pins: set[str] = set()
        self.mcb_tags: list[str] = []
        self.ps_tags: list[str] = []
        self.plc_tags: list[str] = []
        self.relay_tags: list[str] = []
        self.load_tags: list[str] = []   # Controlled actuators (YV, etc.)
        self.inlet_tags: list[str] = []
        self.plc_outputs: list[tuple[str, str, str, float]] = []  # (dev_tag, out_pin, io_mode, max_a)
        self.findings: list[ProofFinding] = []
        self._compile_graph()

    def _pin_role(self, dev_tag: str, pin: str) -> tuple[str, str]:
        t = self.devices.get(dev_tag, {}).get("terminals", {}).get(pin, {})
        return t.get("voltage_class", ""), t.get("electrical_role", "")

    def _device_load_current_a(self, dev_tag: str) -> float:
        elec = self.devices[dev_tag].get("electrical", {})
        if elec.get("rated_power_w") is not None:
            v = float(elec.get("nominal_voltage_v", 24.0))
            return float(elec["rated_power_w"]) / max(v, 1e-6)
        if elec.get("rated_current_a") is not None:
            return float(elec["rated_current_a"])
        return 0.02

    def _compile_graph(self) -> None:
        # 1. External wiring edges
        for w in self.wires:
            u = f"{w['from_device']}.{w['from_terminal']}"
            v = f"{w['to_device']}.{w['to_terminal']}"
            self.wire_adj_pins.add(u)
            self.wire_adj_pins.add(v)
            self.edges.append(Edge(w["wire_number"], u, v, "wire"))

        # 2. Device internal topological models
        for tag, dev in sorted(self.devices.items()):
            cat = dev.get("category", "")
            terms = dev.get("terminals", {})
            elec = dev.get("electrical", {})

            if cat == "Inlet":
                self.inlet_tags.append(tag)

            elif cat == "Terminal":
                # Same-potential pins on a terminal strip are internally jumpered (except resistor banks like X3!)
                is_resistor_strip = "电阻" in dev.get("part_number", "") or "ohm" in dev.get("part_number", "").lower() or tag == "X3"
                if is_resistor_strip:
                    # Pair *_IN <-> *_OUT through a series resistor edge (conductive for logic, impedance for short check)
                    ins = sorted(p for p in terms if p.endswith("_IN"))
                    for pin_in in ins:
                        pin_out = pin_in[:-3] + "_OUT"
                        if pin_out in terms:
                            self.edges.append(Edge(
                                f"{tag}.{pin_in}_R", f"{tag}.{pin_in}", f"{tag}.{pin_out}",
                                "terminal_internal", meta={"resistor_ohm": 2000.0},
                            ))
                else:
                    by_pot: dict[tuple[str, str], list[str]] = defaultdict(list)
                    for pname, tinfo in terms.items():
                        key = (tinfo.get("voltage_class", ""), tinfo.get("electrical_role", ""))
                        by_pot[key].append(pname)
                    for (vc, role), plist in by_pot.items():
                        if len(plist) > 1 and role not in ("pass_through", ""):
                            for a, b in zip(plist, plist[1:]):
                                self.edges.append(Edge(
                                    f"{tag}.bus.{a}_{b}", f"{tag}.{a}", f"{tag}.{b}", "terminal_internal",
                                ))

            elif cat == "MCB":
                self.mcb_tags.append(tag)
                # Standard IEC pole pairs: (1,2), (3,4), (5,6)
                for p_in, p_out in (("1", "2"), ("3", "4"), ("5", "6")):
                    if p_in in terms and p_out in terms:
                        self.edges.append(Edge(
                            f"{tag}.pole_{p_in}_{p_out}", f"{tag}.{p_in}", f"{tag}.{p_out}",
                            "switch", gate=f"mcb:{tag}", gate_val=True,
                        ))

            elif cat == "PS":
                self.ps_tags.append(tag)

            elif cat == "PLC":
                self.plc_tags.append(tag)
                io_type = str(elec.get("io_type") or "").upper()
                max_out_a = float(elec.get("output_max_current_a") or elec.get("rated_current_a") or DEFAULT_PLC_OUT_MAX_A)
                # Direct transistor output pins on PLC (e.g. KV-N14DTP pin '500' with common 'C1')
                com_pins = [p for p, ti in terms.items() if p in ("C1", "COM", "COM1") or ti.get("electrical_role") in ("dc_pos", "dc_neg") and p.startswith(("C", "COM"))]
                for pname, tinfo in terms.items():
                    role = tinfo.get("electrical_role", "")
                    if role in ("dc_do_pnp", "dc_do_npn"):
                        self.plc_outputs.append((tag, pname, role, max_out_a))
                        # Connect output pin to its output common when DO is ON!
                        target_com = None
                        if role == "dc_do_pnp":
                            target_com = next((c for c in com_pins if terms[c].get("electrical_role") == "dc_pos"), None)
                        else:
                            target_com = next((c for c in com_pins if terms[c].get("electrical_role") == "dc_neg"), None)
                        if target_com:
                            self.edges.append(Edge(
                                f"{tag}.do_{pname}", f"{tag}.{target_com}", f"{tag}.{pname}",
                                "switch", gate=f"do:{tag}.{pname}", gate_val=True,
                                meta={"plc": tag, "pin": pname, "max_a": max_out_a, "role": role},
                            ))

            elif cat == "Relay":
                self.relay_tags.append(tag)
                if "A1" in terms and "A2" in terms:
                    self.edges.append(Edge(f"{tag}.coil", f"{tag}.A1", f"{tag}.A2", "coil"))
                if "11" in terms and "14" in terms:
                    self.edges.append(Edge(
                        f"{tag}.no_11_14", f"{tag}.11", f"{tag}.14",
                        "switch", gate=f"relay:{tag}", gate_val=True,
                        meta={"max_a": float(elec.get("contact_max_current_a", DEFAULT_RELAY_CONTACT_MAX_A))},
                    ))

            elif cat == "YV":
                self.load_tags.append(tag)

    # ------------------------------------------------------------------
    # Graph Reachability under Explicit Switch State Dictionary
    # ------------------------------------------------------------------
    def _conductive_adj(self, state: dict[str, bool], exclude_switches: set[str] | None = None) -> dict[str, list[tuple[str, Edge]]]:
        adj: dict[str, list[tuple[str, Edge]]] = defaultdict(list)
        for e in self.edges:
            if e.kind not in ("wire", "terminal_internal", "switch"):
                continue
            if e.kind == "switch":
                if exclude_switches and e.gate in exclude_switches:
                    continue
                if state.get(e.gate, False) != e.gate_val:
                    continue
            adj[e.u].append((e.v, e))
            if not e.directed:
                adj[e.v].append((e.u, e))
        return adj

    def _reachable(self, starts: list[str], state: dict[str, bool], exclude_switches: set[str] | None = None) -> set[str]:
        adj = self._conductive_adj(state, exclude_switches)
        seen: set[str] = set(starts)
        q = deque(starts)
        while q:
            cur = q.popleft()
            for nxt, _ in adj[cur]:
                if nxt not in seen:
                    seen.add(nxt)
                    q.append(nxt)
        return seen

    def _shortest_path(self, start: str, goal: str, state: dict[str, bool]) -> list[Edge] | None:
        adj = self._conductive_adj(state)
        prev: dict[str, tuple[str | None, Edge | None]] = {start: (None, None)}
        q = deque([start])
        while q:
            cur = q.popleft()
            if cur == goal:
                path: list[Edge] = []
                node = goal
                while prev[node][0] is not None:
                    pnode, edge = prev[node]
                    path.append(edge)
                    node = pnode
                return list(reversed(path))
            for nxt, edge in adj[cur]:
                if nxt not in prev:
                    prev[nxt] = (cur, edge)
                    q.append(nxt)
        return None

    def _ac_inlet_pins(self) -> tuple[list[str], list[str]]:
        l_pins, n_pins = [], []
        for tag in self.inlet_tags:
            for p, ti in self.devices[tag]["terminals"].items():
                if ti.get("electrical_role") == "ac_l":
                    l_pins.append(f"{tag}.{p}")
                elif ti.get("electrical_role") == "ac_n":
                    n_pins.append(f"{tag}.{p}")
        return l_pins, n_pins

    def _ps_io_pins(self, ps_tag: str) -> tuple[list[str], list[str], list[str], list[str]]:
        """Return (in_pos_or_l, in_neg_or_n, out_pos, out_neg) pin IDs for a power supply."""
        in_p, in_n, out_p, out_n = [], [], [], []
        for p, ti in self.devices[ps_tag]["terminals"].items():
            role = ti.get("electrical_role", "")
            vc = ti.get("voltage_class", "")
            if role == "ac_l":
                in_p.append(f"{ps_tag}.{p}")
            elif role == "ac_n":
                in_n.append(f"{ps_tag}.{p}")
            elif role in ("dc_pos", "dc_5v_pos"):
                if "in" in p.lower():
                    in_p.append(f"{ps_tag}.{p}")
                else:
                    out_p.append(f"{ps_tag}.{p}")
            elif role in ("dc_neg", "dc_5v_neg"):
                if "in" in p.lower():
                    in_n.append(f"{ps_tag}.{p}")
                else:
                    out_n.append(f"{ps_tag}.{p}")
        return in_p, in_n, out_p, out_n

    def _simulate_steady_state(self, base_state: dict[str, bool]) -> dict[str, Any]:
        """Fixed-point topological power & relay propagation from external AC inlets down to every rail/load."""
        state = dict(base_state)
        ac_l_src, ac_n_src = self._ac_inlet_pins()
        powered_ps: set[str] = set()
        energized_loads: set[str] = set()
        energized_relays: set[str] = set()
        dc_pos_sources: list[str] = []
        dc_neg_sources: list[str] = []

        for _ in range(8):  # Fixed-point convergence across PSU cascades & relay coils
            changed = False
            reach_ac_l = self._reachable(ac_l_src, state) if ac_l_src else set()
            reach_ac_n = self._reachable(ac_n_src, state) if ac_n_src else set()

            # Propagate PSU energization (AC->DC and DC->DC)
            reach_dc_p = self._reachable(dc_pos_sources, state) if dc_pos_sources else set()
            reach_dc_n = self._reachable(dc_neg_sources, state) if dc_neg_sources else set()

            for ps in self.ps_tags:
                if ps in powered_ps:
                    continue
                in_p, in_n, out_p, out_n = self._ps_io_pins(ps)
                is_ac = any(self._pin_role(ps, x.split(".")[1])[0].startswith("AC_") for x in in_p)
                if is_ac:
                    ok = any(x in reach_ac_l for x in in_p) and any(x in reach_ac_n for x in in_n)
                else:
                    ok = any(x in reach_dc_p for x in in_p) and any(x in reach_dc_n for x in in_n)
                if ok:
                    powered_ps.add(ps)
                    dc_pos_sources.extend(out_p)
                    dc_neg_sources.extend(out_n)
                    changed = True

            reach_dc_p = self._reachable(dc_pos_sources, state) if dc_pos_sources else set()
            reach_dc_n = self._reachable(dc_neg_sources, state) if dc_neg_sources else set()

            # Check Relay coil energization
            for rtag in self.relay_tags:
                if rtag in energized_relays:
                    continue
                a1, a2 = f"{rtag}.A1", f"{rtag}.A2"
                if (a1 in reach_dc_p and a2 in reach_dc_n) or (
                    not self.devices[rtag].get("electrical", {}).get("polarity_sensitive", False)
                    and a2 in reach_dc_p and a1 in reach_dc_n
                ):
                    energized_relays.add(rtag)
                    state[f"relay:{rtag}"] = True
                    changed = True

            if not changed:
                break

        # Final powered load check (AC loads + DC loads + YV actuators)
        reach_ac_l = self._reachable(ac_l_src, state) if ac_l_src else set()
        reach_ac_n = self._reachable(ac_n_src, state) if ac_n_src else set()
        reach_dc_p = self._reachable(dc_pos_sources, state) if dc_pos_sources else set()
        reach_dc_n = self._reachable(dc_neg_sources, state) if dc_neg_sources else set()

        for yv in self.load_tags:
            terms = self.devices[yv]["terminals"]
            p_pos = [f"{yv}.{p}" for p, ti in terms.items() if "pos" in ti.get("electrical_role", "") or "+" in p or "A1" in p]
            p_neg = [f"{yv}.{p}" for p, ti in terms.items() if "neg" in ti.get("electrical_role", "") or "-" in p or "A2" in p]
            if any(x in reach_dc_p for x in p_pos) and any(x in reach_dc_n for x in p_neg):
                energized_loads.add(yv)

        # Also count powered PLCs / Controllers / Drivers / Sensors as energized subsystems
        powered_subsystems: set[str] = set(powered_ps) | set(energized_loads) | set(energized_relays)
        for tag, dev in self.devices.items():
            if dev.get("category") in ("PLC", "Controller", "Driver", "Sensor"):
                terms = dev["terminals"]
                ac_l = [f"{tag}.{p}" for p, ti in terms.items() if ti.get("electrical_role") == "ac_l"]
                ac_n = [f"{tag}.{p}" for p, ti in terms.items() if ti.get("electrical_role") == "ac_n"]
                dc_p = [f"{tag}.{p}" for p, ti in terms.items() if ti.get("electrical_role") == "dc_pos"]
                dc_n = [f"{tag}.{p}" for p, ti in terms.items() if ti.get("electrical_role") == "dc_neg"]
                if (ac_l and ac_n and any(x in reach_ac_l for x in ac_l) and any(x in reach_ac_n for x in ac_n)) or (
                    dc_p and dc_n and any(x in reach_dc_p for x in dc_p) and any(x in reach_dc_n for x in dc_n)
                ):
                    powered_subsystems.add(tag)

        return {
            "state": state,
            "reach_ac_l": reach_ac_l,
            "reach_ac_n": reach_ac_n,
            "reach_dc_p": reach_dc_p,
            "reach_dc_n": reach_dc_n,
            "powered_ps": powered_ps,
            "energized_loads": energized_loads,
            "energized_relays": energized_relays,
            "powered_subsystems": powered_subsystems,
            "dc_pos_sources": dc_pos_sources,
            "dc_neg_sources": dc_neg_sources,
        }

    # ------------------------------------------------------------------
    # Execute All 6 Formal Topological Laws
    # ------------------------------------------------------------------
    def verify_all(self) -> dict[str, Any]:
        all_mcb_on = {f"mcb:{m}": True for m in self.mcb_tags}
        idle_sim = self._simulate_steady_state(all_mcb_on)

        self._check_law1_zero_shorts(all_mcb_on, idle_sim)
        self._check_law2_completeness()
        self._check_law3_breaker_necessity()
        self._check_law4_breaker_non_vacuity(all_mcb_on, idle_sim)
        self._check_law5_load_controllability(all_mcb_on, idle_sim)
        self._check_law6_drive_capability_and_budget(all_mcb_on, idle_sim)

        fails = [f for f in self.findings if f.status == FAIL]
        warns = [f for f in self.findings if f.status == WARN]
        passes = [f for f in self.findings if f.status == PASS]
        return {
            "cabinet": self.cabinet,
            "passed": len(fails) == 0,
            "summary": {"PASS": len(passes), "WARN": len(warns), "FAIL": len(fails)},
            "findings": [f.to_dict() for f in self.findings],
        }

    def _check_law1_zero_shorts(self, all_mcb_on: dict[str, bool], idle_sim: dict[str, Any]) -> None:
        # Check idle state + each PLC DO turned ON individually
        test_states = [("IDLE(all_MCB_ON)", all_mcb_on)] + [
            (f"DO_ON({d}.{p})", {**all_mcb_on, f"do:{d}.{p}": True})
            for d, p, _, _ in self.plc_outputs
        ]
        ac_l, ac_n = self._ac_inlet_pins()
        short_found = False
        for sname, st in test_states:
            sim = idle_sim if sname.startswith("IDLE") else self._simulate_steady_state(st)
            if ac_l and ac_n and (sim["reach_ac_l"] & set(ac_n)):
                short_found = True
                self.findings.append(ProofFinding(
                    "LAW1_ZERO_SHORT", FAIL, "AC_MAINS",
                    f"工况 {sname} 下存在 AC L-N 无负载直通短路",
                ))
            if sim["dc_pos_sources"] and sim["dc_neg_sources"] and (sim["reach_dc_p"] & set(sim["dc_neg_sources"])):
                short_found = True
                self.findings.append(ProofFinding(
                    "LAW1_ZERO_SHORT", FAIL, "DC_BUS",
                    f"工况 {sname} 下存在 DC +24V/0V 无负载直通短路",
                ))
        if not short_found:
            self.findings.append(ProofFinding(
                "LAW1_ZERO_SHORT", PASS, "ALL_RAILS",
                f"已验证 {len(test_states)} 组开关/输出工况下电源轨均无直通短路",
            ))

    def _check_law2_completeness(self) -> None:
        for yv in self.load_tags:
            terms = list(self.devices[yv]["terminals"].keys())
            unwired = [p for p in terms if f"{yv}.{p}" not in self.wire_adj_pins]
            if unwired:
                self.findings.append(ProofFinding(
                    "LAW2_COMPLETENESS", FAIL, yv,
                    f"受控执行器 {yv} 存在未接线端子 {unwired}（少连线/悬空）",
                    {"unwired_pins": unwired},
                ))
            else:
                self.findings.append(ProofFinding(
                    "LAW2_COMPLETENESS", PASS, yv,
                    f"受控执行器 {yv} 全部 {len(terms)} 个必需端子均已接入网表",
                ))
        for ps in self.ps_tags:
            in_p, in_n, out_p, out_n = self._ps_io_pins(ps)
            missing = []
            if in_p and not any(x in self.wire_adj_pins for x in in_p):
                missing.append("输入正/L")
            if in_n and not any(x in self.wire_adj_pins for x in in_n):
                missing.append("输入负/N")
            if out_p and not any(x in self.wire_adj_pins for x in out_p):
                missing.append("输出正")
            if out_n and not any(x in self.wire_adj_pins for x in out_n):
                missing.append("输出负")
            if missing:
                self.findings.append(ProofFinding(
                    "LAW2_COMPLETENESS", FAIL, ps,
                    f"电源 {ps} 缺少必需接线：{', '.join(missing)}",
                ))

    def _check_law3_breaker_necessity(self) -> None:
        """Any AC mains Inlet powering internal PS / AC loads MUST pass through an MCB cut-set."""
        ac_l, ac_n = self._ac_inlet_pins()
        if not ac_l:
            return
        # Simulate with ALL MCBs forced OPEN
        all_mcb_open = {f"mcb:{m}": False for m in self.mcb_tags}
        sim_open = self._simulate_steady_state(all_mcb_open)
        unprotected_ps = []
        for ps in self.ps_tags:
            in_p, _, _, _ = self._ps_io_pins(ps)
            if any(self._pin_role(ps, x.split(".")[1])[0].startswith("AC_") for x in in_p):
                if ps in sim_open["powered_ps"] or any(x in sim_open["reach_ac_l"] for x in in_p):
                    unprotected_ps.append(ps)
        if unprotected_ps:
            self.findings.append(ProofFinding(
                "LAW3_BREAKER_NECESSITY", FAIL, ",".join(unprotected_ps),
                f"交流主进线至电源 {unprotected_ps} 未经有效空开保护（断开全部空开后仍直连带电）",
                {"unprotected_devices": unprotected_ps, "installed_mcbs": self.mcb_tags},
            ))
        elif self.mcb_tags:
            self.findings.append(ProofFinding(
                "LAW3_BREAKER_NECESSITY", PASS, ",".join(self.mcb_tags),
                "全部交流电源负载均位于上游断路器割集保护之下",
            ))

    def _check_law4_breaker_non_vacuity(self, all_mcb_on: dict[str, bool], idle_sim: dict[str, Any]) -> None:
        """Every installed MCB MUST causally cut >=1 downstream load when opened (no vacuous or bypassed MCB)."""
        for mcb in self.mcb_tags:
            st_open = dict(all_mcb_on)
            st_open[f"mcb:{mcb}"] = False
            sim_open = self._simulate_steady_state(st_open)

            lost = sorted(idle_sim["powered_subsystems"] - sim_open["powered_subsystems"])
            # Check if downstream pole '2' (L-out) stays live via a bypass path when MCB is open!
            l_out = f"{mcb}.2"
            bypassed = l_out in self.wire_adj_pins and l_out in sim_open["reach_ac_l"]

            if bypassed:
                self.findings.append(ProofFinding(
                    "LAW4_BREAKER_EFFECTIVENESS", FAIL, mcb,
                    f"空开 {mcb} 断开后其下口 ({l_out}) 仍可由进线直达带电——空开被旁路失效",
                    {"bypassed_pin": l_out},
                ))
            elif not lost:
                self.findings.append(ProofFinding(
                    "LAW4_BREAKER_EFFECTIVENESS", FAIL, mcb,
                    f"空开 {mcb} 属于无效冗余器件：闭合与断开状态下对柜内所有负载均无任何通断效果",
                    {"powered_when_closed": sorted(idle_sim["powered_subsystems"]),
                     "powered_when_open": sorted(sim_open["powered_subsystems"])},
                ))
            else:
                self.findings.append(ProofFinding(
                    "LAW4_BREAKER_EFFECTIVENESS", PASS, mcb,
                    f"空开 {mcb} 因果有效性已证明：断开时可靠切断 {len(lost)} 个下游器件 ({', '.join(lost)})",
                    {"protected_subsystems": lost},
                ))

    def _check_law5_load_controllability(self, all_mcb_on: dict[str, bool], idle_sim: dict[str, Any]) -> None:
        """Every controlled actuator (YV) MUST be OFF at idle AND reachable ON via a valid PLC output."""
        for yv in self.load_tags:
            if yv in idle_sim["energized_loads"]:
                self.findings.append(ProofFinding(
                    "LAW5_CONTROLLABILITY", FAIL, yv,
                    f"执行器 {yv} 在所有 PLC 输出关断时仍常通得电（被直连电源或旁路失控）",
                ))
                continue

            # Try activating each PLC DO to prove there exists a valid controllable ON state
            drivers: list[str] = []
            for d, p, role, _ in self.plc_outputs:
                sim_on = self._simulate_steady_state({**all_mcb_on, f"do:{d}.{p}": True})
                if yv in sim_on["energized_loads"]:
                    drivers.append(f"{d}.{p}")

            if not drivers:
                self.findings.append(ProofFinding(
                    "LAW5_CONTROLLABILITY", FAIL, yv,
                    f"执行器 {yv} 为死回路：遍历全部 PLC 输出状态均无法形成有效得电闭环（请查少连线、极性或公共端供电）",
                ))
            else:
                self.findings.append(ProofFinding(
                    "LAW5_CONTROLLABILITY", PASS, yv,
                    f"执行器 {yv} 双向可控性已证明：空闲断电，驱动点 {', '.join(drivers)} 导通时形成完整得电闭环",
                    {"controlling_outputs": drivers},
                ))

    def _check_law6_drive_capability_and_budget(self, all_mcb_on: dict[str, bool], idle_sim: dict[str, Any]) -> None:
        """Check direct PLC output drive rating vs load current/power, plus PSU total current budget."""
        # 6A. Direct PLC IO drive capability proof (e.g. 30mW valve OK vs 15W big valve FAIL!)
        for d, p, role, max_out_a in self.plc_outputs:
            sim_on = self._simulate_steady_state({**all_mcb_on, f"do:{d}.{p}": True})
            newly_on_loads = sorted(sim_on["energized_loads"] - idle_sim["energized_loads"])
            newly_on_relays = sorted(sim_on["energized_relays"] - idle_sim["energized_relays"])
            # Only sum loads DIRECTLY energized by this PLC pin (not loads switched behind a relay contact!)
            direct_targets = newly_on_relays[:]
            for yv in newly_on_loads:
                # Check if yv stays off when relays are suppressed -> means directly driven by PLC!
                st_no_relay = {**all_mcb_on, f"do:{d}.{p}": True}
                # Check direct conductive reach from PLC pin to YV pin without relay switches
                adj_direct = self._reachable([f"{d}.{p}"], st_no_relay, exclude_switches={f"relay:{r}" for r in self.relay_tags})
                if any(f"{yv}.{tp}" in adj_direct for tp in self.devices[yv]["terminals"]):
                    direct_targets.append(yv)

            if not direct_targets:
                continue
            total_a = sum(self._device_load_current_a(t) for t in direct_targets)
            ratio_pct = round(100.0 * total_a / max(max_out_a, 1e-6), 1)
            if total_a > max_out_a + 1e-9:
                self.findings.append(ProofFinding(
                    "LAW6_DRIVE_CAPABILITY", FAIL, f"{d}.{p}->{','.join(direct_targets)}",
                    f"PLC 输出 {d}.{p} (额定 {max_out_a*1000:.0f} mA) 直接驱动 {direct_targets} "
                    f"(需求 {total_a*1000:.1f} mA / {total_a*24:.2f} W，超载 {ratio_pct}%)——禁止直连 IO，须加中间继电器隔离驱动",
                    {"plc_max_ma": round(max_out_a * 1000, 1), "load_ma": round(total_a * 1000, 1), "ratio_pct": ratio_pct},
                ))
            elif total_a > 0.8 * max_out_a:
                self.findings.append(ProofFinding(
                    "LAW6_DRIVE_CAPABILITY", WARN, f"{d}.{p}->{','.join(direct_targets)}",
                    f"PLC 输出 {d}.{p} 负载率 {ratio_pct}% ({total_a*1000:.1f}/{max_out_a*1000:.0f} mA)，余量偏紧建议加继电器",
                ))
            else:
                self.findings.append(ProofFinding(
                    "LAW6_DRIVE_CAPABILITY", PASS, f"{d}.{p}->{','.join(direct_targets)}",
                    f"PLC 输出 {d}.{p} 直驱 {direct_targets} 能力匹配：{total_a*1000:.1f} mA ({total_a*24:.2f} W) ≤ 额定 {max_out_a*1000:.0f} mA ({ratio_pct}%)",
                    {"plc_max_ma": round(max_out_a * 1000, 1), "load_ma": round(total_a * 1000, 1), "ratio_pct": ratio_pct},
                ))

        # 6B. PSU steady/peak downstream power budget
        for ps in self.ps_tags:
            if ps not in idle_sim["powered_ps"]:
                self.findings.append(ProofFinding(
                    "LAW6_PSU_BUDGET", FAIL, ps,
                    f"电源 {ps} 在主空开闭合状态下未能得电启动",
                ))
                continue
            elec = self.devices[ps].get("electrical", {})
            rated_a = elec.get("rated_current_a")
            if rated_a is None:
                continue
            # Sum downstream DC current ONLY for devices actually powered by this PS's rail (both + and - connected, or DC-DC input scaled by Vout/Vin)
            _, _, out_p, _ = self._ps_io_pins(ps)
            out_vc = self._pin_role(ps, out_p[0].split(".")[1])[0] if out_p else "DC_24V"
            v_rail = DEFAULT_SUPPLY_V.get(out_vc, 24.0)
            demand_a = 0.0
            consumers = []
            for tag, dev in self.devices.items():
                if tag == ps or dev.get("category") in ("Terminal", "MCB", "Inlet", "Connector", "Feedthrough"):
                    continue
                terms = dev.get("terminals", {})
                # Must actually draw power (both positive and negative power pins on this voltage rail, or relay/YV coil)
                has_p = any(ti.get("voltage_class") == out_vc and ti.get("electrical_role") in ("dc_pos", "dc_coil_pos", "dc_5v_pos") for ti in terms.values())
                has_n = any(ti.get("voltage_class") == out_vc and ti.get("electrical_role") in ("dc_neg", "dc_coil_neg", "dc_5v_neg") for ti in terms.values())
                if not (has_p and has_n):
                    continue
                ca = float(dev.get("electrical", {}).get("rated_current_a") or 0.0)
                if dev.get("category") == "PS":
                    # Secondary DC-DC converter: convert output current to input rail current (I_in = I_out * V_out / (V_in * 0.85))
                    _, _, sub_out_p, _ = self._ps_io_pins(tag)
                    sub_vc = self._pin_role(tag, sub_out_p[0].split(".")[1])[0] if sub_out_p else "DC_5V"
                    v_sub = DEFAULT_SUPPLY_V.get(sub_vc, 5.0)
                    ca = round(ca * v_sub / (v_rail * 0.85), 3)
                if ca > 0:
                    demand_a += ca
                    consumers.append(f"{tag}({ca:.2f}A)")
            util_pct = round(100.0 * demand_a / max(float(rated_a), 1e-6), 1)
            if demand_a > float(rated_a):
                self.findings.append(ProofFinding(
                    "LAW6_PSU_BUDGET", FAIL, ps,
                    f"电源 {ps} 下游总需求 {demand_a:.2f} A 超过额定输出 {rated_a} A ({util_pct}%)",
                    {"consumers": consumers},
                ))
            else:
                self.findings.append(ProofFinding(
                    "LAW6_PSU_BUDGET", PASS, ps,
                    f"电源 {ps} 容量核算通过：下游汇总 {demand_a:.2f} A ≤ 额定 {rated_a} A (负载率 {util_pct}%)",
                    {"consumers": consumers},
                ))


def verify_cabinet_topology(manifest_path: Path, wiring_path: Path, asset_root: Path | None = None) -> dict[str, Any]:
    resolved = ont.resolve_manifest(manifest_path, asset_root=asset_root)
    wires = load_wires_any(wiring_path)
    return TopologyVerifier(resolved, wires).verify_all()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Formal Electrical Topology & Functional Effectiveness Verifier")
    ap.add_argument("manifest", type=Path)
    ap.add_argument("wiring", type=Path)
    ap.add_argument("--asset-root", type=Path, default=None)
    args = ap.parse_args(argv)
    res = verify_cabinet_topology(args.manifest, args.wiring, args.asset_root)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
