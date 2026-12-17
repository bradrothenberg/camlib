"""A sweep proof with no budget says the two numbers that give it one (#668).

The proof's budget is the gouge tolerance less the target's own error and a numerical guard. With the defaults of
`export_surface_mesh` (an error up to 0.005 mm) and `MaterialCheck` (a 0.001 mm tolerance) there is none on a curved
part. The strict default stays; the message gives the smallest gouge tolerance and the largest target error that
leave a budget, and each of them, taken as written, restores the proof.
"""

import os
import re
import unittest

from camlib.material import Options, SurfaceTarget
from camlib.motion import Line, Motion
from camlib.simulation import Simulation, StockSpec
from camlib.surface import SurfaceMesh
from camlib.verification import MaterialCheck, StreamChecks
from test_simulation import tool

# A flat target at Z 4 under a 12 x 8 x 6 mm blank; the move cuts well above it.
FLAT = (((-10, -10, 4), (30, -10, 4), (30, 30, 4)), ((-10, -10, 4), (30, 30, 4), (-10, 30, 4)))


def proof(surface_error_mm, options=None):
    """The sweep proof's report of one material check on the flat target."""
    target = SurfaceTarget("surface", "1", SurfaceMesh(FLAT, surface_error_mm), 0)
    check = MaterialCheck(target) if options is None else MaterialCheck(target, options=options)
    with Simulation(
        StockSpec((0, 0, 0), (12, 8, 6), 0.5),
        (tool(),),
        revision="1",
        initial_position_mm=(2, 4, 8),
        verification=StreamChecks(material=(check,)),
        executable=os.environ.get("CAMLIB_TEST_ENGINE"),
    ) as sim:
        list(sim.motions((Motion(1, "cut", "t1", Line((2, 4, 8), (10, 4, 8)), 600),)))
        (update,) = (u for u in sim.finish_updates() if u.kind == "material")
        return update.check["sweep_proof"]


class ProofBudgetMessageTest(unittest.TestCase):
    def test_no_budget_names_the_tolerance_and_the_target_error_that_give_one(self):
        error = 0.004756823095924265  # the issue's target error, from a default export of a curved part
        said = proof(error)["unavailable"]
        self.assertIsNotNone(said)
        self.assertIn(f"gouge tolerance 0.001 mm and target mesh surface error {error} mm leave no proof budget", said)
        least = float(
            re.search(r"gouge tolerance of at least ([0-9.]+) mm \(Options\(gouge_tolerance_mm=", said).group(1)
        )
        most = float(
            re.search(r"surface_error_mm is at most ([0-9.]+) mm \(camlib\.cadquery\.export_surface_mesh", said).group(
                1
            )
        )
        # The smallest tolerance above the error, and the largest error under the tolerance, to a nanometre.
        self.assertGreater(least, error)
        self.assertLess(least - error, 2.1e-6)
        self.assertLess(most, 0.001)
        self.assertLess(0.001 - most, 2.1e-6)
        # Each of them, as written, gives the proof its budget; a nanometre the other way does not.
        self.assertIsNone(proof(error, Options(gouge_tolerance_mm=least)).get("unavailable"))
        self.assertIsNone(proof(most).get("unavailable"))
        self.assertIsNotNone(proof(error, Options(gouge_tolerance_mm=least - 2e-6)).get("unavailable"))
        self.assertIsNotNone(proof(most + 2e-6).get("unavailable"))

    def test_the_strict_default_stands_and_an_exact_target_needs_nothing(self):
        # Nothing is loosened to make a proof: the default tolerance is still 0.001 mm, and a target with no error
        # of its own has its whole budget under it.
        self.assertEqual(Options().comparison_tolerance_mm, 0.001)
        self.assertIsNone(Options().gouge_tolerance_mm)
        self.assertIsNone(proof(0.0).get("unavailable"))


if __name__ == "__main__":
    unittest.main()
