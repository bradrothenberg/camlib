"""The moves a sweep proof leaves unproven are named, with where and why (#667).

A 12 x 8 x 6 mm blank over a flat part at Z 4. One operation cuts clear above the part, one runs its cutter 1 mm
into it. The record's `sweep_proof` lists the second's moves (operation, cursor, tool tip, reason), the deepest cell
it leaves undecided or definite with the moves reaching it, and the export text repeats the first. The gouge
summary's volume is split, so excess within tolerance is not read as a gouge.
"""

import os
import unittest

from camlib.material import Options, SurfaceTarget
from camlib.motion import Line, Motion
from camlib.simulation import Simulation, StockSpec
from camlib.surface import SurfaceMesh
from camlib.verification import MaterialCheck, StreamChecks
from test_simulation import tool

FLAT = (((-10, -10, 4), (30, -10, 4), (30, 30, 4)), ((-10, -10, 4), (30, 30, 4), (-10, 30, 4)))


def record(moves, options=None):
    target = SurfaceTarget("surface", "1", SurfaceMesh(FLAT, 0.0), 0)
    check = MaterialCheck(target, options=options or Options(gouge_tolerance_mm=0.01))
    with Simulation(
        StockSpec((0, 0, 0), (12, 8, 6), 0.5),
        (tool(),),
        revision="1",
        initial_position_mm=(2, 4, 8),
        verification=StreamChecks(material=(check,)),
        executable=os.environ.get("CAMLIB_TEST_ENGINE"),
    ) as sim:
        list(sim.motions(moves))
        (update,) = (u for u in sim.finish_updates() if u.kind == "material")
        return update.check


def moves(depth):
    """Down to Z 5 and across (clear of the part), then across again at `depth`."""
    return (
        Motion(1, "clear", "t1", Line((2, 4, 8), (2, 4, 5)), 200, kind="plunge"),
        Motion(2, "clear", "t1", Line((2, 4, 5), (10, 4, 5)), 600),
        Motion(3, "deep", "t1", Line((10, 4, 5), (10, 4, depth)), 200, kind="plunge"),
        Motion(4, "deep", "t1", Line((10, 4, depth), (2, 4, depth)), 600),
    )


class UnprovenMovesTest(unittest.TestCase):
    def test_a_clear_program_lists_no_move(self):
        proof = record(moves(4.5))["sweep_proof"]
        self.assertEqual((proof["proven_moves"], proof["unproven_moves"]), (4, 0))
        self.assertEqual(proof["unproven"], [])
        self.assertNotIn("undecided", proof)

    def test_the_moves_into_the_part_are_named_with_where_and_why(self):
        check = record(moves(3.0))
        proof = check["sweep_proof"]
        self.assertEqual((proof["proven_moves"], proof["unproven_moves"]), (2, 2))
        listed = proof["unproven"]
        self.assertEqual(
            [(m["motion"], m["operation"], m["tool"], m["reason"]) for m in listed],
            [
                (3, "deep", "t1", "contact"),
                (4, "deep", "t1", "contact"),
            ],
        )
        self.assertEqual((listed[0]["from_mm"], listed[0]["to_mm"]), ([10.0, 4.0, 5.0], [10.0, 4.0, 3.0]))
        self.assertEqual((listed[1]["from_mm"], listed[1]["to_mm"]), ([10.0, 4.0, 3.0], [2.0, 4.0, 3.0]))
        self.assertLess(listed[0]["cursor"], listed[1]["cursor"])
        # The deepest definite gouge cell is theirs, by the same cursors.
        self.assertTrue(proof["gouge_moves"])
        self.assertLessEqual(set(proof["gouge_moves"]), {m["cursor"] for m in listed})
        # The same run, the same record.
        self.assertEqual(record(moves(3.0))["sweep_proof"], proof)
        # The gouge's volume: 1 mm deep under the 4 mm cutter's 8 mm path. All of the lower bound is in definite
        # cells here, and it is a real volume (at least the cells wholly under the path).
        gouge = check["report"]["gouge"]
        self.assertGreater(gouge["definite_cells"], 0)
        self.assertGreater(gouge["definite_volume_mm3"], 8 * 3 * 1.0 * 0.9)
        self.assertLessEqual(gouge["definite_volume_mm3"], gouge["volume_mm3"][0])

    def test_excess_within_tolerance_is_volume_but_not_definite_volume(self):
        # 0.004 mm into the part with a 0.01 mm tolerance: within tolerance everywhere, so no definite cell and no
        # definite volume, while the raw volume's lower bound is above zero. That is the reading #667 asked about.
        check = record(moves(3.996))
        gouge = check["report"]["gouge"]
        self.assertEqual(gouge["definite_cells"], 0)
        self.assertEqual(gouge["definite_volume_mm3"], 0.0)
        self.assertGreater(gouge["volume_mm3"][0], 0.0)

    def test_an_undecided_cell_is_named_with_the_moves_reaching_it(self):
        # 0.1 mm into the part: the cells wholly under the cutter are definite, those its edge crosses hold stock
        # anywhere from the cut to the blank's top, so they are possible gouges only, and the unproven pass is on
        # them: the proof decides none. The deepest is named, with the pass.
        check = record(moves(3.9))
        proof, gouge = check["sweep_proof"], check["report"]["gouge"]
        self.assertGreater(gouge["possible_only_cells"], 0)
        self.assertEqual(proof["decided_cells"], 0)
        undecided = proof["undecided"]
        x0, y0, x1, y1 = undecided["cell"]["xy_mm"]
        # At the cutter's edge along the pass (Y 4, X 2 to 10, radius 2): within a cell of it.
        self.assertTrue(-0.5 <= x0 and x1 <= 12.5 and 1.5 <= y0 and y1 <= 6.5, undecided)
        low, high = undecided["cell"]["actual_height_mm"]
        self.assertAlmostEqual(low, 3.9, places=4)
        self.assertEqual(high, 6.0)
        self.assertAlmostEqual(undecided["cell"]["gouge_height_mm"][1], 0.1, places=4)
        deep = [m["cursor"] for m in proof["unproven"]]
        self.assertTrue(undecided["moves"])
        self.assertLessEqual(set(undecided["moves"]), set(deep))
        from camlib.export import _unproven_moves

        text = _unproven_moves(proof)
        self.assertIn(
            f"the deepest cell left undecided is at X{(x0 + x1) / 2:.3f} Y{(y0 + y1) / 2:.3f}, its stock between "
            "Z3.900 and Z6.000, at most 0.1000 mm below the part (unproven moves reaching it: "
            f"{', '.join(map(str, undecided['moves']))})",
            text,
        )
        # A program the proof clears has none.
        self.assertNotIn("undecided", record(moves(4.5))["sweep_proof"])

    def test_the_export_text_names_the_first_move(self):
        check = record(moves(3.992))
        proof = check["sweep_proof"]
        from camlib.export import _unproven_moves

        text = _unproven_moves(proof)
        first = proof["unproven"][0]
        self.assertIn(f"the first is move {first['cursor']} of operation 'deep'", text)
        self.assertIn("tool tip X10.000 Y4.000 Z5.000 to X10.000 Y4.000 Z3.992", text)
        self.assertIn("runs along a wall or floor, or cuts into it", text)
        self.assertIn("sweep_proof['unproven'] lists all 2, in operation 'deep'", text)


if __name__ == "__main__":
    unittest.main()
