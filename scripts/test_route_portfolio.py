import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import capsule_check as cc
import harness_pack as pack
import route_portfolio


def route(*points, diameter=2, **extra):
    return dict(points=list(points), diameter=diameter, fillet_radius=0, **extra)


def wire(name, row, *, direction=(1, 0, 0), **extra):
    return dict(
        wire_number=name,
        start=row["points"][0],
        end=row["points"][-1],
        start_direction=direction,
        end_direction=(-1, 0, 0),
        diameter=row["diameter"],
        fillet_radius=row["fillet_radius"],
        **extra,
    )


class RoutePortfolioTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.selector = pack.build_selector(Path(folder.name))

    def merge(self, wires, incumbent, alternatives, *, fixed=None, ducts=()):
        return route_portfolio.merge(
            wires, ducts, fixed or {}, incumbent, alternatives, selector=self.selector
        )

    def test_combine_two_partial_solutions_and_choose_a_compatible_sleeve(self):
        first = route((0, 0, 0), (20, 0, 0))
        second = route((0, 3, 0), (60, 3, 0))
        blocked = dict(second, fittings=[route((7, 3, 0), (13, 3, 0), diameter=6)])
        clear = dict(
            second,
            fittings=[route((40, 3, 0), (46, 3, 0), diameter=6)],
            splice_center_mm=(43, 3, 0),
        )
        wires = [
            wire("first", first),
            wire("second", second, inline_fitting={"length": 6}),
        ]
        incumbent = {"first": first}
        result = self.merge(wires, incumbent, [{"second": blocked}, {"second": clear}])
        self.assertEqual(result, {"first": first, "second": clear})
        self.assertEqual(incumbent, {"first": first})

    def test_a_coverage_gain_cannot_install_a_cross_cabinet_lead(self):
        ducts = [cc.Duct(("near", -50, -40, 280, True), 0),
                 cc.Duct(("remote", 300, -120, 140, False), 0)]
        escaped = route((0, 0, 18), (0, -10, 18), (300, -10, 18), (300, 35, 18))
        definition = wire("pending", escaped, direction=(0, -1, 0))
        self.assertEqual(route_portfolio.merge([definition], ducts, {}, {},
                                               [{"pending": escaped}], check_entries=True), {})

    def test_fixed_fitting_blocks_an_otherwise_clear_conductor(self):
        fixed = route(
            (0, 0, 0),
            (50, 0, 0),
            fittings=[route((20, 0, 0), (24, 0, 0), diameter=5)],
        )
        blocked = route((0, 3, 0), (50, 3, 0))
        clear = route((0, 3, 0), (10, 8, 0), (34, 8, 0), (50, 3, 0))
        result = self.merge(
            [wire("moving", blocked)],
            {"moving": blocked},
            [{"moving": clear}],
            fixed={"installed": fixed},
        )
        self.assertEqual(result, {"moving": clear})

    def test_fixed_conductor_blocks_a_candidate_fitting(self):
        fixed = route((0, 0, 0), (20, 0, 0))
        conductor = route((0, 3, 0), (50, 3, 0))
        blocked = dict(
            conductor, fittings=[route((10, 3, 0), (16, 3, 0), diameter=6)]
        )
        wires = [wire("moving", conductor, inline_fitting={"length": 6})]
        self.assertEqual(
            self.merge(
                wires,
                {},
                [{"moving": blocked}, {"moving": conductor}],
                fixed={"installed": fixed},
            ),
            {},
        )

    def test_insulation_surfaces_can_touch_without_penetration(self):
        first = route((0, 0, 0), (50, 0, 0))
        second = route((0, 2, 0), (50, 2, 0))
        wires = [wire("first", first), wire("second", second)]
        self.assertEqual(
            self.merge(wires, {"first": first}, [{"second": second}]),
            {"first": first, "second": second},
        )

    def test_a_compatible_incumbent_survives_a_weaker_selector_result(self):
        first = route((0, 0, 0), (50, 0, 0))
        second = route((0, 6, 0), (50, 6, 0))
        detour = route((0, 0, 0), (25, -5, 0), (50, 0, 0))
        incumbent = {"first": first, "second": second}
        wires = [wire("first", first), wire("second", second)]
        with patch.object(route_portfolio, "_select", return_value={}) as select:
            result = self.merge(wires, incumbent, [{"first": detour}])
        select.assert_called_once()
        self.assertEqual(result, incumbent)

    def test_feasibility_search_recovers_full_coverage_after_a_partial_pick(self):
        local = route((0, 0, 0), (50, 0, 0))
        detour = route((0, 0, 0), (8, 7, 0), (42, 7, 0), (50, 0, 0))
        crossing = route((25, -2, 0), (25, 3, 0))
        wires = [wire("first", local), wire("second", crossing)]
        native_run = route_portfolio.subprocess.run

        def skip_full_coverage(args, **kwargs):
            if args[-1] == "--ranked":
                args[2].write_text("0 -1\n")
            else:
                native_run(args, **kwargs)

        with patch.object(route_portfolio.subprocess, "run", side_effect=skip_full_coverage):
            result = self.merge(
                wires, {"first": local}, [{"first": detour}, {"second": crossing}]
            )
        self.assertEqual(result, {"first": detour, "second": crossing})

    def test_bounded_search_can_skip_a_group_when_full_coverage_is_impossible(self):
        blocking = route((0, 0, 0), (50, 0, 0))
        first = route((10, -5, 0), (10, 5, 0))
        second = route((40, -5, 0), (40, 5, 0))
        wires = [wire("blocking", blocking), wire("first", first), wire("second", second)]
        native_run = route_portfolio.subprocess.run
        modes = []

        def simulate_partial_pick(args, **kwargs):
            modes.append(args[-1])
            if args[-1] == "--ranked":
                args[2].write_text("0 -1 -1\n")
            else:
                native_run(args, **kwargs)

        with patch.object(route_portfolio.subprocess, "run", side_effect=simulate_partial_pick):
            result = self.merge(
                wires, {"blocking": blocking}, [{"first": first}, {"second": second}]
            )
        self.assertEqual(modes, ["--ranked", "--portfolio"])
        self.assertEqual(result, {"first": first, "second": second})

    def test_coverage_precedes_front_exposure(self):
        ducts = [cc.Duct(("row", 0, 0, 100, True), 0)]
        terminal = (30, -50, 30)
        local = route(
            terminal,
            (30, -50, 43),
            (30, -20, 43),
            (30, -20, 22),
            (30, 0, 22),
            (80, 0, 22),
        )
        detour = route(
            terminal,
            (30, -50, 43),
            (60, -50, 43),
            (60, -20, 43),
            (60, -20, 22),
            (60, 0, 22),
            (80, 0, 22),
        )
        second = route((8, -20, 22), (45, -20, 22))
        first_wire = wire("first", local, direction=(0, 0, 1))
        wires = [first_wire, wire("second", second)]
        result = self.merge(
            [first_wire], {"first": detour}, [{"first": local}], ducts=ducts
        )
        self.assertEqual(result, {"first": local})
        result = self.merge(
            wires, {"first": local}, [{"first": detour}, {"second": second}], ducts=ducts
        )
        self.assertEqual(result, {"first": detour, "second": second})


if __name__ == "__main__":
    unittest.main()
