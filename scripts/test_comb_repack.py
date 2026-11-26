"""Acceptance checks for measured comb entries and transactional local reordering."""
import unittest
from unittest.mock import patch

import autoroute as ar
import capsule_check as cc


class CombRepackTests(unittest.TestCase):
    duct = ('channel', 0., 0., 200., True)

    def branches(self, left, right):
        def wire(name, x, dest, z):
            return dict(wire_number=name, start=(x, -70., z), end=(dest, -70., z), diameter=2.4,
                        start_direction=(0, 1, 0), end_direction=(0, 1, 0), fillet_radius=4.)
        a, b = wire('a', left, 105., 26.), wire('b', right, 150., 34.)
        b['layers'] = [26.]
        return [a, b]

    def solve(self, wires, **profile):
        result = ar.autoroute([self.duct], wires, profile=profile)
        report = cc.check_routes(result['routes'], wires, [self.duct])
        self.assertTrue(report['passed'], report)
        self.assertEqual(set(result['terminal_entries']), set(result['routes']))
        return result

    def test_measure_the_first_crossing_and_rescue_a_shared_opening(self):
        wires = self.branches(48.5, 51.5)
        initial = self.solve(wires, comb_repack_retries=0)
        packed = self.solve(wires)
        def cost(result):
            lateral = [e['lateral_mm'] for row in result['terminal_entries'].values() for e in row.values()]
            return max(lateral), sum(lateral)
        before, after = cost(initial), cost(packed)
        self.assertLess(after[0], before[0])
        self.assertLess(after[1], before[1])
        self.assertEqual(packed['terminal_entries']['b']['start']['nearest_opening_mm'], (48., 52.))
        self.assertAlmostEqual(packed['terminal_entries']['b']['start']['minimum_lateral_mm'], 0.8)
        for wire in wires:
            name = wire['wire_number']
            for end in ('start', 'end'):
                path = packed['routes'][name]
                if end == 'end':
                    path = path[::-1]
                dx = dy = 0.
                for _, a, b, _ in cc.pieces(cc.clean(path), wire['fillet_radius']):
                    crossed = a[1] <= -12.5 <= b[1] and a[1] != b[1]
                    t = (-12.5 - a[1]) / (b[1] - a[1]) if crossed else 1.
                    dx += t * abs(b[0] - a[0])
                    dy += t * abs(b[1] - a[1])
                    if crossed:
                        break
                else:
                    self.fail(f'{name} {end} missed the comb')
                row = packed['terminal_entries'][name][end]
                self.assertEqual(row['kind'], 'side')
                for actual, expected in zip(row['point'], cc.along(a, cc.sub(b, a), t)):
                    self.assertAlmostEqual(actual, expected)
                self.assertAlmostEqual(row['lateral_mm'], dx)
                self.assertAlmostEqual(row['backtrack_mm'], dy - abs(-12.5 - path[0][1]))

    def test_rejected_reorder_restores_the_complete_plan(self):
        wires = self.branches(45.5, 49.)
        wires[0]['layers'] = [26.]
        with patch.object(ar, 'route_one', wraps=ar.route_one) as attempt:
            before = self.solve(wires, comb_repack_retries=0)
            baseline_count = attempt.call_count
            attempt.reset_mock()
            after = self.solve(wires)
            self.assertGreater(attempt.call_count, baseline_count)
        for key in ('routes', 'lengths_mm', 'terminal_entries', 'fill_ratios'):
            self.assertEqual(after[key], before[key])
        self.assertEqual(list(after['routes']), list(before['routes']))

    def test_equidistant_openings_accept_the_unobstructed_side(self):
        wire = self.branches(55., 51.5)[0]
        clip = {'clip': (47., -15., 14., 53., -10., 53.)}
        result = ar.autoroute([self.duct], [wire], clip)
        self.assertTrue(cc.check_routes(result['routes'], [wire], [self.duct], clip)['passed'])
        row = result['terminal_entries']['a']['start']
        self.assertEqual(row['nearest_openings_mm'], ((48., 52.), (58., 62.)))
        self.assertEqual(row['nearest_opening_mm'], (58., 62.))
        self.assertAlmostEqual(row['minimum_lateral_mm'], 4.3)

    def test_mouth_and_interior_have_distinct_first_entries(self):
        for start, end, kind, x in (((-30., 0., 30.), (230., 0., 30.), 'mouth', 0.),
                                    ((60., 0., 30.), (135., 0., 30.), 'inside', 60.)):
            with self.subTest(kind=kind):
                wire = dict(wire_number='trunk', start=start, end=end, diameter=2., fillet_radius=4.)
                row = self.solve([wire])['terminal_entries']['trunk']
                self.assertEqual([row[k]['kind'] for k in ('start', 'end')], [kind, kind])
                self.assertAlmostEqual(row['start']['point'][0], x)
                self.assertNotIn('lateral_mm', row['start'])


if __name__ == '__main__':
    unittest.main()
