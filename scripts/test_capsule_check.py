import unittest

import capsule_check as cc


class CapsuleGeometryTest(unittest.TestCase):
    def test_checks_actual_thickness_on_both_sides_of_the_comb(self):
        record = dict(name='riser', x=0, y=0, length=40, horizontal=False,
                      side_wall_thickness_mm=.24)
        duct = cc.Duct(record, 0)
        for x in (-13.5, 13.5):
            with self.subTest(x=x):
                points = [(x, 4, 16), (x, 26, 16)]
                wire = dict(wire_number='lead', start=points[0], end=points[-1], diameter=1.8)
                result = cc.check_routes({'lead': points}, [wire], [record], profile={'plate_z': 0})
                self.assertEqual(result['wall_collisions'][0]['reason'], 'duct solid')
                self.assertEqual(result['wall_collisions'][0]['duct'], duct.name)
                thin = dict(record, side_wall_thickness_mm=0)
                self.assertTrue(cc.check_routes({'lead': points}, [wire], [thin],
                                               profile={'plate_z': 0})['passed'])

        points = [(18, 10, 16), (0, 10, 16)]
        wire = dict(wire_number='lead', start=points[0], end=points[-1], diameter=1.8)
        self.assertTrue(cc.check_routes({'lead': points}, [wire], [record],
                                       profile={'plate_z': 0, 'fillet_radius': 2})['passed'])

    def test_complete_paths_reject_nonlocal_overlap_and_allow_tangency(self):
        for separation in (1.99, 2.0):
            with self.subTest(separation=separation):
                # The central return crosses the earlier straight run at y=0.
                points = [(0, 0, 0), (30, 0, 0), (30, 20, 0), (10, 20, separation),
                          (10, -20, separation), (40, -20, separation)]
                wire = dict(wire_number='lead', start=points[0], end=points[-1], diameter=2.)
                _, issues, _ = cc.geometry(points, wire, [], [], 4.)
                if separation < 2.0:
                    self.assertEqual(issues[0]['reason'], 'wire self-intersection')
                else:
                    self.assertEqual(issues, [])
                self.assertEqual(cc.geometry(points[:-1], wire, [], [], 4.)[1], [])


if __name__ == '__main__':
    unittest.main()
