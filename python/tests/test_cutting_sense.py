"""Climb or conventional milling along the part's walls (#618), measured on the moves.

With a clockwise spindle (M3) a wall on the right of the travel is climb milled, on the left conventional
(docs/operations.md, Parallel finishing; G41 is climb with M3). Each cut along a wall is classified by which
side of it the wall lies on, independently of the flags that chose it.
"""

import math
import unittest
from dataclasses import replace

from camlib.operations import (
    AdaptiveClearing,
    Facing,
    OffsetClearing,
    Pocket,
    RasterClearing,
    Roughing,
    Scallop,
    Waterline,
)
from camlib.simulation import OperationUpdate, Simulation, StockSpec
from camlib.tools import BallEndMill, EndMill, HolderSection, ToolAssembly

RADIUS = 2.0
BOSS = (15.0, 15.0, 25.0, 25.0)  # x0, y0, x1, y1 of the part's boss


def tool():
    return ToolAssembly(
        't1', EndMill('em4', diameter=4, flute_length=20, overall_length=50), 30, 60, (HolderSection(30, 60, 6, 6),)
    )


def part():
    import cadquery as cq

    base = cq.Workplane('XY').box(40, 40, 2, centered=False)
    boss = cq.Workplane('XY').box(10, 10, 6, centered=False).translate((15, 15, 2))
    return base.union(boss)


CUTTING = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, tool_number=1, length_register=1, coolant='flood')


def roughing(**parameters):
    return Roughing.from_solid(
        'rough',
        tool(),
        part(),
        top_z_mm=8,
        floor_z_mm=2,
        stepdown_mm=3,
        clearance_z_mm=12,
        radial_allowance_mm=0.2,
        bottom_allowance_mm=0.2,
        **CUTTING,
        **parameters,
    )


def wall_sides(operation):
    """Length of cuts beside the boss with the boss on the right (climb) and on the left (conventional)."""
    right = left = 0.0
    config = dict(
        stock=StockSpec((0, 0, 0), (40, 40, 8), 0.4),
        tools=(tool(),),
        operations=(operation,),
        initial_position_mm=(0, 0, 12),
        revision='sense-1',
    )
    with Simulation(**config) as sim:
        for update in sim.run_operations():
            if isinstance(update, OperationUpdate):
                continue
            curve = update.motion['curve']
            if curve['kind'] != 'line':
                continue
            a, b = curve['start'], curve['end']
            if abs(a[2] - b[2]) > 1e-6:
                continue
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            px, py = min(max(mx, BOSS[0]), BOSS[2]), min(max(my, BOSS[1]), BOSS[3])
            if not RADIUS - 0.1 < math.hypot(mx - px, my - py) < RADIUS + 0.6:
                continue
            tx, ty = b[0] - a[0], b[1] - a[1]
            length = math.hypot(tx, ty)
            if length < 1e-6:
                continue
            if tx * (py - my) - ty * (px - mx) < 0:
                right += length
            else:
                left += length
    return right, left


class RoughingCuttingSense(unittest.TestCase):
    def test_offset_roughing_climbs_round_the_part_by_default(self):
        right, left = wall_sides(roughing(clearing=OffsetClearing(1.5)))
        self.assertGreater(right, 30)
        self.assertEqual(left, 0)

    def test_conventional_roughing_runs_the_other_way(self):
        right, left = wall_sides(roughing(clearing=OffsetClearing(1.5), cutting_sense='conventional'))
        self.assertEqual(right, 0)
        self.assertGreater(left, 30)

    def test_a_stated_clockwise_keeps_its_direction(self):
        self.assertIs(roughing(clearing=RasterClearing(1.5), clockwise=True).to_dict()['clockwise'], True)
        self.assertIs(roughing(clearing=RasterClearing(1.5)).to_dict()['clockwise'], False)
        self.assertNotIn('cutting_sense', roughing(clearing=RasterClearing(1.5)).to_dict())

    def test_clockwise_and_cutting_sense_must_agree(self):
        with self.assertRaisesRegex(ValueError, 'state one'):
            roughing(clearing=RasterClearing(1.5), clockwise=True, cutting_sense='climb').to_dict()
        with self.assertRaisesRegex(ValueError, "'climb' or 'conventional'"):
            roughing(clearing=RasterClearing(1.5), cutting_sense='down').to_dict()

    def test_adaptive_clearing_takes_the_operations_sense(self):
        data = roughing(clearing=AdaptiveClearing(0.5), cutting_sense='conventional').to_dict()
        self.assertEqual(data['clearing']['cutting_sense'], 'conventional')
        with self.assertRaisesRegex(ValueError, 'disagree'):
            roughing(clearing=AdaptiveClearing(0.5, cutting_sense='climb'), cutting_sense='conventional').to_dict()


class FacingCuttingSense(unittest.TestCase):
    def facing(self, **parameters):
        return Facing('face', tool(), 7, 1, 3, 12, **CUTTING, **parameters)

    def rows(self, operation):
        """Each row's position across, and its signed length along, in cutting order."""
        across = 1 if operation.axis == 'x' else 0
        rows = []
        config = dict(
            stock=StockSpec((0, 0, 0), (20, 16, 8), 0.4),
            tools=(tool(),),
            operations=(operation,),
            initial_position_mm=(-10, -10, 12),
            revision='sense-1',
        )
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    continue
                motion = update.motion
                a, b = motion['curve']['start'], motion['curve']['end']
                if motion['kind'] != 'cut' or a[across] != b[across] or a[2] != b[2]:
                    continue
                if not rows or rows[-1][0] != a[across]:
                    rows.append([a[across], 0.0])
                rows[-1][1] += b[1 - across] - a[1 - across]
        return rows

    def test_one_way_rows_cut_with_the_uncut_stock_on_the_sense_side(self):
        # The stock still to cut lies toward the next row: on the right of the travel is climb with M3.
        for axis in ('x', 'y'):
            for sense in ('climb', 'conventional'):
                rows = self.rows(self.facing(axis=axis, mode='one_way', cutting_sense=sense))
                self.assertGreater(len(rows), 2)
                for (at, along), (next_at, _) in zip(rows, rows[1:]):
                    if next_at == at:
                        continue  # the next depth
                    # Along X the next row is to the left of +X travel when it lies at higher Y; along Y, to the right
                    # of +Y travel when it lies at higher X.
                    right = along * (next_at - at) < 0 if axis == 'x' else along * (next_at - at) > 0
                    self.assertEqual(right, sense == 'climb', (axis, sense, at, next_at, along))

    def test_zigzag_and_automatic_axis_refuse_a_sense(self):
        with self.assertRaisesRegex(ValueError, "mode='one_way'"):
            self.facing(cutting_sense='climb').to_dict()
        with self.assertRaisesRegex(ValueError, "axis 'x' or 'y'"):
            self.facing(axis='auto', mode='one_way', auto_rapid_mm_min=5000, cutting_sense='climb').to_dict()
        self.assertNotIn('cutting_sense', self.facing(mode='one_way', cutting_sense='climb').to_dict())


class WaterlineCuttingSense(unittest.TestCase):
    """A boss (material inside its outline) and a walled cavity (material outside it), both 6 mm tall on a base."""

    BOSS = (8.0, 15.0, 18.0, 25.0)
    FRAME = (30.0, 8.0, 52.0, 32.0)
    CAVITY = (36.0, 14.0, 46.0, 26.0)

    @classmethod
    def setUpClass(cls):
        import cadquery as cq
        from camlib.cadquery import export_surface_mesh

        def box(x0, y0, x1, y1, height, z=2):
            return cq.Workplane('XY').box(x1 - x0, y1 - y0, height, centered=False).translate((x0, y0, z))

        part = box(0, 0, 60, 40, 2, 0).union(box(*cls.BOSS, 6)).union(box(*cls.FRAME, 6).cut(box(*cls.CAVITY, 6)))
        cls.mesh = export_surface_mesh(part, source=dict(model='boss and cavity', revision='1'))
        cls.tool = ToolAssembly(
            't1',
            BallEndMill('b4', diameter=4, flute_length=20, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 6, 6),),
        )

    def nearest_material(self, x, y):
        """The nearest point of a wall's material to (x, y), and which wall; None away from them."""
        x0, y0, x1, y1 = self.CAVITY
        if x0 < x < x1 and y0 < y < y1:
            d, point = min((x - x0, (x0, y)), (x1 - x, (x1, y)), (y - y0, (x, y0)), (y1 - y, (x, y1)))
            return point, 'cavity'
        for name, (a0, b0, a1, b1) in (('boss', self.BOSS), ('frame', self.FRAME)):
            px, py = min(max(x, a0), a1), min(max(y, b0), b1)
            if math.hypot(x - px, y - py) < RADIUS + 0.6:
                return (px, py), name
        return None, None

    def sides(self, **parameters):
        operation = Waterline('wl', self.tool, self.mesh, -1, 8, 3, 1, 12, **CUTTING, **parameters)
        lengths = {}
        config = dict(
            stock=StockSpec((0, 0, -1), (60, 40, 8.2), 0.4),
            tools=(self.tool,),
            operations=(operation,),
            initial_position_mm=(0, 0, 12),
            revision='sense-1',
        )
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate) or update.motion['kind'] != 'cut':
                    continue
                curve = update.motion['curve']
                a, b = curve['start'], curve['end']
                if curve['kind'] != 'line' or a[2] < 3 or a[2] != b[2]:
                    continue
                mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
                point, wall = self.nearest_material(mx, my)
                length = math.hypot(b[0] - a[0], b[1] - a[1])
                if wall is None or length < 1e-6:
                    continue
                right = (b[0] - a[0]) * (point[1] - my) - (b[1] - a[1]) * (point[0] - mx) < 0
                key = (wall, 'climb' if right else 'conventional')
                lengths[key] = lengths.get(key, 0) + length
        return lengths

    def test_contours_climb_by_default_round_bosses_and_in_cavities(self):
        import warnings

        with warnings.catch_warnings():
            warnings.simplefilter('ignore')  # the raw blank is cut at full depth: what is measured is the direction
            for parameters, sense in (({}, 'climb'), ({'cutting_sense': 'conventional'}, 'conventional')):
                lengths = self.sides(**parameters)
                other = 'conventional' if sense == 'climb' else 'climb'
                for wall in ('boss', 'frame', 'cavity'):
                    self.assertGreater(lengths.get((wall, sense), 0), 20, (parameters, lengths))
                    self.assertEqual(lengths.get((wall, other), 0), 0, (parameters, lengths))

    def test_a_stated_reverse_keeps_its_direction(self):
        operation = Waterline('wl', self.tool, self.mesh, -1, 8, 3, 1, 12, **CUTTING)
        self.assertIs(operation.to_dict()['reverse'], True)
        self.assertIs(replace(operation, reverse=False).to_dict()['reverse'], False)
        with self.assertRaisesRegex(ValueError, 'state one'):
            replace(operation, reverse=False, cutting_sense='climb').to_dict()


class PocketCuttingSense(unittest.TestCase):
    def pocket(self, **parameters):
        # Only its serialized direction is checked: the region is not read.
        return Pocket('pocket', tool(), {}, 8, 4, 2, 1.5, 12, **CUTTING, **parameters)

    def test_cutting_sense_sets_the_wall_direction(self):
        self.assertNotIn('boundary_clockwise', self.pocket().to_dict())
        self.assertNotIn('boundary_clockwise', self.pocket(cutting_sense='climb').to_dict())
        self.assertIs(self.pocket(cutting_sense='conventional').to_dict()['boundary_clockwise'], True)
        self.assertNotIn('cutting_sense', self.pocket(cutting_sense='conventional').to_dict())
        with self.assertRaisesRegex(ValueError, 'state one'):
            self.pocket(boundary_clockwise=True, cutting_sense='climb').to_dict()


class ScallopCuttingSense(unittest.TestCase):
    """Scallop's passes climb by default (the engine orients each from its distance field; tests/patterns.rs measures
    the cut direction round a dome); the sense is sent only when stated."""

    def scallop(self, **parameters):
        # Only the serialized direction is checked: the surface is not read.
        return Scallop('sc', tool(), {}, 0, 0.5, 12, **CUTTING, **parameters)

    def test_cutting_sense_is_sent_when_stated(self):
        self.assertNotIn('cutting_sense', self.scallop().to_dict())
        self.assertEqual(self.scallop(cutting_sense='climb').to_dict()['cutting_sense'], 'climb')
        self.assertEqual(self.scallop(cutting_sense='conventional').to_dict()['cutting_sense'], 'conventional')
        self.assertEqual(
            self.scallop(cutting_sense='conventional', intrinsic_spacing=True).to_dict()['pattern'],
            {'kind': 'scallop_intrinsic'},
        )
        with self.assertRaisesRegex(ValueError, "cutting_sense must be 'climb' or 'conventional'"):
            self.scallop(cutting_sense='down').to_dict()


if __name__ == '__main__':
    unittest.main()


class ParallelPassAngle(unittest.TestCase):
    """#618: the raster's pass angle reaches the engine only when given, and cutting_sense follows the side the rows
    step to: toward +Y along X (and at any angle off the axes, to the rows' left), toward +X along Y."""

    def parallel(self, **parameters):
        from camlib.operations import Parallel

        return Parallel('par', tool(), {'triangles': []}, 0, 0.5, 12, **CUTTING, **parameters)

    def test_pass_angle_is_sent_when_given(self):
        self.assertNotIn('pass_angle_deg', self.parallel().to_dict())
        self.assertEqual(self.parallel(pass_angle_deg=30).to_dict()['pass_angle_deg'], 30)

    def test_cutting_sense_follows_the_rows_side_at_an_angle(self):
        for angle, climb_reverse in ((None, True), (0, True), (30, True), (210, True), (90, False), (-90, False)):
            with self.subTest(angle=angle):
                climb = self.parallel(one_way=True, cutting_sense='climb', pass_angle_deg=angle).to_dict()
                conventional = self.parallel(one_way=True, cutting_sense='conventional', pass_angle_deg=angle)
                self.assertEqual(climb['reverse'], climb_reverse)
                self.assertEqual(conventional.to_dict()['reverse'], not climb_reverse)


class ScallopHeight(unittest.TestCase):
    """#618: scallop_height_mm reaches the engine only when given (Parallel, the pattern operations, Waterline)."""

    def test_scallop_height_is_sent_when_given(self):
        from camlib.operations import Parallel, Scallop

        parallel = Parallel('par', tool(), {'triangles': []}, 0, 0, 12, **CUTTING)
        self.assertNotIn('scallop_height_mm', parallel.to_dict())
        self.assertEqual(replace(parallel, scallop_height_mm=0.01).to_dict()['scallop_height_mm'], 0.01)
        scallop = Scallop('sc', tool(), {'triangles': []}, 0, 0, 12, **CUTTING)
        self.assertNotIn('scallop_height_mm', scallop.to_dict())
        self.assertEqual(replace(scallop, scallop_height_mm=0.02).to_dict()['scallop_height_mm'], 0.02)


class ContainBy(unittest.TestCase):
    """#618: contain_by reaches the engine only when given, and only as one of its three values."""

    def test_contain_by_is_sent_when_given_and_checked(self):
        from camlib.operations import Parallel, Scallop

        parallel = Parallel('par', tool(), {'triangles': []}, 0, 0.5, 12, **CUTTING)
        self.assertNotIn('contain_by', parallel.to_dict())
        self.assertEqual(replace(parallel, contain_by='contact').to_dict()['contain_by'], 'contact')
        scallop = Scallop('sc', tool(), {'triangles': []}, 0, 0.5, 12, **CUTTING)
        self.assertEqual(replace(scallop, contain_by='center').to_dict()['contain_by'], 'center')
        with self.assertRaisesRegex(ValueError, "contain_by must be"):
            replace(parallel, contain_by='edge').to_dict()


class WallPassesOption(unittest.TestCase):
    """#618: Contour's wall passes as the engine reads them."""

    def test_wall_passes_dict_and_count_check(self):
        from camlib.operations import WallPasses

        self.assertEqual(WallPasses(3, 0.5).to_dict(), {'count': 3, 'stepover_mm': 0.5})
        with self.assertRaisesRegex(ValueError, 'positive integer'):
            WallPasses(0, 0.5).to_dict()


class PocketWallPasses(unittest.TestCase):
    """#638: Pocket's wall passes reach the engine only when given, as Contour's do."""

    def pocket(self, **parameters):
        # Only the serialized operation is checked: the region is not read.
        return Pocket('pocket', tool(), {}, 8, 4, 2, 1.5, 12, **CUTTING, **parameters)

    def test_wall_passes_are_sent_when_given(self):
        from camlib.operations import AdaptivePocket, RestPocket, WallPasses

        self.assertNotIn('wall_passes', self.pocket().to_dict())
        self.assertEqual(
            self.pocket(wall_passes=WallPasses(3, 0.5)).to_dict()['wall_passes'], {'count': 3, 'stepover_mm': 0.5}
        )
        rest = RestPocket('rest', tool(), {}, 8, 4, 2, 1.5, 12, **CUTTING, wall_passes=WallPasses(2, 0.4))
        self.assertEqual(rest.to_dict()['wall_passes'], {'count': 2, 'stepover_mm': 0.4})
        adaptive = AdaptivePocket('ad', tool(), {}, 8, 4, 2, 1.5, 12, **CUTTING)
        self.assertNotIn('wall_passes', adaptive.to_dict())


class WaterlineAxialStock(unittest.TestCase):
    """#639: Waterline's floor stock reaches the engine only when given."""

    def test_axial_stock_is_sent_when_given(self):
        from camlib.operations import Waterline

        waterline = Waterline('wl', tool(), {'triangles': []}, -1, 8, 3, 1, 12, **CUTTING)
        self.assertNotIn('axial_stock_to_leave_mm', waterline.to_dict())
        self.assertEqual(replace(waterline, axial_stock_to_leave_mm=0.3).to_dict()['axial_stock_to_leave_mm'], 0.3)
