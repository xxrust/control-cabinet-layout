"""Geometry-based comb routing regressions. Run with python3 test_comb_routing.py."""
import unittest

import capsule_check as cc
from autoroute import autoroute


def make_wire(name, start, end, direction, diameter=2.4, **devices):
    return dict(wire_number=name, start=start, end=end, diameter=diameter,
                start_direction=direction, end_direction=direction, fillet_radius=4.0,
                **devices)


class CombRoutingTests(unittest.TestCase):
    def checked_crossings(self, duct, wires, obstacles=(), plate=12.6):
        """Return coordinates on the near comb wall of the actual filleted routes."""
        profile = {'plate_z': plate}
        result = autoroute([duct], wires, obstacles, profile=profile)
        routes = result['routes']
        self.assertEqual(set(routes), {wire['wire_number'] for wire in wires})
        report = cc.check_routes(routes, wires, [duct], obstacles, profile=profile)
        self.assertTrue(report['passed'], report)
        axis = 0 if duct['horizontal'] else 1
        side = 1 - axis
        origin = (duct['x'], duct['y'])
        pitch = duct.get('comb_pitch_mm', 10.0)
        width = duct.get('comb_slot_width_mm', 4.0)
        offset = duct.get('comb_offset_mm', 0.0)
        crossings = {}
        for wire in wires:
            name = wire['wire_number']
            toward = wire['start_direction'][side]
            wall = origin[side] - toward * 12.5
            points = cc.clean(routes[name])
            self.assertEqual(points[0], wire['start'])
            self.assertEqual(points[-1], wire['end'])
            pieces = list(cc.pieces(points, wire['fillet_radius']))
            for tip, adjacent in ((pieces[0][1], pieces[0][2]),
                                  (pieces[-1][2], pieces[-1][1])):
                delta = cc.sub(adjacent, tip)
                self.assertGreater(toward * delta[side], 0)
                self.assertAlmostEqual(delta[axis], 0)
                self.assertAlmostEqual(delta[2], 0)
            self.assertAlmostEqual(result['lengths_mm'][name],
                                   cc.filleted_length(points, wire['fillet_radius']))
            found = []
            for _, a, b, sagitta in pieces:
                if (a[side] < wall) == (b[side] < wall):
                    continue
                point = cc.along(a, cc.sub(b, a), (wall - a[side]) / (b[side] - a[side]))
                station = point[axis] - origin[axis]
                self.assertGreater(station, 0)
                self.assertLess(station, duct['length'])
                slot = offset + round((station - offset) / pitch) * pitch
                # Read the opening from the input dimensions, independently of Duct.slots.
                self.assertLessEqual(abs(station - slot) + wire['diameter'] / 2 + sagitta,
                                     width / 2 + 1e-8)
                found.append((slot, point[2]))
            self.assertEqual(len(found), 2, (name, found))
            crossings[name] = found
        return routes, crossings

    def test_two_depths_share_a_tooth_after_relabelling_and_axis_changes(self):
        # Both projected pin pairs straddle the same tooth. Their insulation fits
        # at different depths, including when both ends have the same device tag.
        cases = [(True, 1, (0, 0, 0), ('orange', 'violet'), {}),
                 (True, 1, (0, 0, 0), ('violet', 'orange'), {}),
                 (False, -1, (27, -33, 5), ('bobbin-k', 'bobbin-a'),
                  {'from_device': 'left bank', 'to_device': 'right bank'}),
                 (True, 1, (-36, 81, -4), ('line 72', 'line 01'),
                  {'from_device': 'bank', 'to_device': 'bank'})]
        for horizontal, sign, (dx, dy, dz), names, devices in cases:
            with self.subTest(horizontal=horizontal, offset=(dx, dy, dz), ids=names):
                def point(station, depth):
                    x, y = (station, -72 * sign) if horizontal else (-72 * sign, station)
                    return (x + dx, y + dy, depth + dz)

                toward = (0, sign, 0) if horizontal else (sign, 0, 0)
                duct = dict(name='channel ' + names[0], x=dx, y=dy,
                            horizontal=horizontal, length=160)
                wires = [make_wire(name, point(station, depth), point(station + 60, depth),
                                   toward, **devices)
                         for name, station, depth in zip(names, (48.5, 51.5), (28, 37))]
                for order in (wires, list(reversed(wires))):
                    _, hits = self.checked_crossings(duct, order, plate=12.6 + dz)
                    for i, tooth in enumerate((50.0, 110.0)):
                        self.assertEqual([hits[n][i][0] for n in names], [tooth, tooth])
                        self.assertGreaterEqual(abs(hits[names[0]][i][1] - hits[names[1]][i][1]),
                                                wires[0]['diameter'])

    def test_four_depths_share_one_opening_with_zero_lateral_travel(self):
        duct = dict(name='horizontal', x=0., y=0., horizontal=True, length=160.)
        wires = [make_wire(str(i), (60.2, -75., z), (120.2, -75., z), (0, 1, 0))
                 for i, z in enumerate((26., 30.5, 35., 39.5))]
        routes, hits = self.checked_crossings(duct, wires)
        for wire in wires:
            name = wire['wire_number']
            self.assertEqual([u for u, _ in hits[name]], [60., 120.])
            self.assertTrue(all(z == wire['start'][2] for _, z in hits[name]))
            # Derive the outside excursion directly from the accepted segments.
            for points in (routes[name], routes[name][::-1]):
                x = points[0][0]
                for _, a, b, _ in cc.pieces(points, wire['fillet_radius']):
                    self.assertAlmostEqual(a[0], x)
                    self.assertAlmostEqual(b[0], x)
                    if max(a[1], b[1]) >= -12.5:
                        break

    def test_manufacturer_pitch_phase_and_clear_width(self):
        for pitch, width, offset, diameter in ((7.5, 6.5, 1.25, 4.8), (13., 5.5, 2., 3.5)):
            with self.subTest(pitch=pitch, width=width, offset=offset):
                duct = dict(name='nonstock', x=-21., y=18., length=160., horizontal=True,
                            comb_pitch_mm=pitch, comb_slot_width_mm=width, comb_offset_mm=offset)
                stations = [offset + pitch * i for i in (5, 10)]
                a, b = [(duct['x'] + s, -54., 33.) for s in stations]
                wires = [make_wire('loom', a, b, (0, 1, 0), diameter)]
                routes, hits = self.checked_crossings(duct, wires)
                self.assertEqual([hit[0] for hit in hits['loom']], stations)
                # The identical path and centreline should physically hit the teeth
                # if the slot is narrowed below the actual insulation diameter.
                narrow = dict(duct, comb_slot_width_mm=diameter - 0.6)
                report = cc.check_routes(routes, wires, [narrow])
                self.assertTrue(report['wall_collisions'], report)

    def test_nearby_obstruction_falls_back_to_a_farther_opening(self):
        duct = dict(name='north', x=0., y=0., length=200., horizontal=True)
        wire = make_wire('branch', (60., -80., 29.), (140., -80., 29.), (0, 1, 0))
        _, baseline = self.checked_crossings(duct, [wire])
        self.assertEqual([u for u, _ in baseline['branch']], [60., 140.])
        # This clip blocks three adjacent comb openings at every legal height.
        obstacle = {'cable clip': ((46., -15., 14.), (74., -10., 53.))}
        _, obstructed = self.checked_crossings(duct, [wire], obstacle)
        entry, exit_ = obstructed['branch']
        self.assertGreaterEqual(abs(entry[0] - wire['start'][0]), 20)
        self.assertEqual(exit_[0], 140.)


if __name__ == '__main__':
    unittest.main()
