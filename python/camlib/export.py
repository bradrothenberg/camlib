"""Export acceptance: a machine-ready program is released only when every
non-clear verification result has been accepted on purpose.

Posting already refuses output that does not match the planned motion. The
stream's geometric checks (scene bodies such as fixtures, stock contact,
material) report per move; this gate turns their violations and uncertain
results into a refusal unless the caller accepts that kind explicitly.
"""

from __future__ import annotations

import math

ACCEPTABLE = frozenset(("uncertain", "violation", "unchecked_machine"))


class ExportRefused(ValueError):
    """The program has unaccepted verification findings; nothing was written.

    ``findings``: the non-clear results (each with its move, status and
    detail). ``statuses``: the result kinds that were not accepted."""

    def __init__(self, findings, statuses):
        self.findings = tuple(findings)
        self.statuses = tuple(sorted(statuses))
        # The first result shown is a violation when there is one.
        first = next((f for f in self.findings if f.get("status") == "violation"), None)
        first = first or (self.findings[0] if self.findings else {})
        moves, routes = located(self.findings)
        count = f"{len(moves)} move(s)" + (f" and {len(routes)} route(s)" if routes else "")
        # Leaving the machine's travel is not something to accept (#489): say
        # what moves the program back inside it. Any other violation is a
        # definite fault (a gouge beyond the tolerance, a collision): the way
        # out is a changed job, never an acceptance or a tolerance (#495).
        # Only uncertainty is offered an acceptance.
        if leaves_travel(self.findings):
            remedy = (
                "move the parts, the setup's work offset or its start inside the machine's travel, or declare "
                "the machine's real travel if this one is wrong"
            )
        elif "violation" in self.statuses and rounding_gouge(first) is not None:
            # The one violation a tolerance decides: a cut no deeper than the
            # control's own word resolution can put it (#596).
            remedy = "set that gouge tolerance, or fix the job: a violation is not released by accepting it"
        elif "violation" in self.statuses:
            remedy = "fix the job: a violation is not released by accepting it or by a larger tolerance"
        else:
            remedy = f"fix the job, or pass accept={{{', '.join(repr(s) for s in self.statuses)}}} to release it anyway"
        super().__init__(
            f"export refused: {count} with unaccepted "
            f"{'/'.join(self.statuses)} verification results (first at {_at(first)}: "
            f"{describe(first)}); {remedy}"
        )


def leaves_travel(results):
    """Whether any gated result is a move beyond the machine's travel."""
    for result in results:
        for detail in result.get("findings") or ():
            inner = detail.get("finding", detail) if isinstance(detail, dict) else None
            if isinstance(inner, dict) and inner.get("kind") == "machine_travel":
                return True
    return False


def located(results):
    """The distinct moves and routes gated results are at.

    A machine-check result groups findings of one severity, each at its own
    move (``motion_id``) or declared route; any other result is at its
    ``completed`` move."""
    moves, routes = set(), set()
    for result in results:
        details = [d for d in result.get("findings") or () if isinstance(d, dict) and "motion_id" in d]
        if not details:
            if result.get("completed") is not None:
                moves.add(result["completed"])
            continue
        for detail in details:
            if detail["motion_id"] is not None:
                moves.add(detail["motion_id"])
            elif detail.get("route") is not None:
                routes.add(detail["route"])
    return moves, routes


def _at(result):
    if result.get("completed") is not None:
        return f"move {result['completed']}"
    route = next((d.get("route") for d in result.get("findings") or () if isinstance(d, dict) and d.get("route")), None)
    return f"route {route}" if route is not None else "no move"


def describe(result):
    """One line naming what a gated result found.

    A gated result's ``findings`` hold either motion findings (a scene or
    stock contact: its kind and the object it touches) or one material
    report (the stock compared with the part: its target and the gouge
    assessment, and the residual one when material is left)."""
    detail = next(iter(result.get("findings") or ()), None)
    if detail is None:
        return f"{result.get('status', 'unclear')} result without a localized finding"
    if "gouge" in detail and "residual" in detail:
        return _material(detail)
    if "bodies" in detail:
        return f"{detail.get('kind', 'machine check')} {' / '.join(detail['bodies'])}: {detail.get('detail', '')}"
    detail = detail.get("finding", detail)
    text = f"{detail.get('kind', 'finding')} {detail.get('object_id', '(no object)')}"
    if detail.get("kind") == "machine_travel":
        # Where, by how much, and (when the finding states it) which axis and limit (#489).
        if detail.get("detail"):
            text += f": {detail['detail']}"
        witness = detail.get("witness") or {}
        tip, beyond = witness.get("tip_mm"), witness.get("margin_lower_mm")
        if tip is not None and beyond is not None:
            text += f" (the tip at work ({', '.join(f'{v:.3f}' for v in tip)}) mm, {beyond:.3f} mm or more beyond it)"
    return text


def _material(report):
    # A lathe report has no target identity: its target is the turned part.
    target = f"target {report['target_id']}" if report.get("target_id") else "the turned part"
    gouge, residual = report["gouge"], report["residual"]
    text = f"material gouge {gouge['assessment']} on {target} ({_cells(gouge)})"
    if residual["assessment"] != "within_tolerance":
        text += f", residual {residual['assessment']} ({_cells(residual)})"
    if not report["complete"]:
        text += ", analysis incomplete"
        stop = (report.get("stats") or {}).get("stopped_by")
        if stop is not None:
            # Which work budget stopped it, and what would complete it (#108).
            text += f" ({stop['message']})"
    proof = report.get("sweep_proof")
    if gouge["definite_cells"]:
        # A definite gouge: where, how deep, which moves; a tolerance only
        # where the control's word resolution alone explains the depth.
        return text + _definite_gouge(report.get("deepest_gouge"), proof, _rounding(report))
    if proof is not None and proof["decided_cells"] != gouge["possible_only_cells"]:
        if proof.get("unavailable"):
            text += f"; per-move proof unavailable: {proof['unavailable']}"
        else:
            text += (
                f"; per-move proof: {proof['unproven_moves']} of {proof['proven_moves'] + proof['unproven_moves']} "
                f"moves not proven within {proof['tolerance_mm']} mm"
                f"{_unproven_moves(proof)}"
                f"{_tangent_bound(proof, report.get('posted_words'))}"
            )
    return text


_UNPROVEN = dict(
    no_proof="no move can be proven",
    tool_shape="the tool's shape has no proof at this tolerance",
    contact="the tool is not clear of the part by the proof's margin: it runs along a wall or floor, or cuts into it",
    below_floor="the tool reaches below the target's floor",
    work_limit="the proof's work limit for one move ran out",
)


def _unproven_moves(proof):
    """Which moves were not proven, where and why (#667).

    The first of them in full and the operations of the rest that the proof
    lists (``sweep_proof['unproven']``, at most 64), and the deepest cell it
    leaves undecided with the moves that reach it.
    """
    listed = proof.get("unproven")
    text = ""
    if listed:
        first = listed[0]
        operations = list(dict.fromkeys(move["operation"] for move in listed))
        where = " to ".join("X{:.3f} Y{:.3f} Z{:.3f}".format(*first[end]) for end in ("from_mm", "to_mm"))
        text += (
            f": the first is move {first['cursor']} of operation {first['operation']!r}, tool tip {where} "
            f"({_UNPROVEN.get(first['reason'], first['reason'])})"
        )
        rest = proof["unproven_moves"] - len(listed)
        text += f"; sweep_proof['unproven'] lists {'the first ' if rest else 'all '}{len(listed)}"
        text += f", in operation{'s' if len(operations) > 1 else ''} {', '.join(map(repr, operations))}"
    cell = proof.get("undecided")
    if cell is not None:
        x0, y0, x1, y1 = cell["cell"]["xy_mm"]
        text += (
            f"; the deepest cell left undecided is at X{(x0 + x1) / 2:.3f} Y{(y0 + y1) / 2:.3f}, its stock between "
            f"Z{cell['cell']['actual_height_mm'][0]:.3f} and Z{cell['cell']['actual_height_mm'][1]:.3f}, at most "
            f"{cell['cell']['gouge_height_mm'][1]:.4f} mm below the part"
        )
        if cell.get("moves"):
            text += f" (unproven moves reaching it: {', '.join(map(str, cell['moves'][:8]))}"
            text += ", ...)" if len(cell["moves"]) > 8 else ")"
    return text


# The largest XY distance a 3-decimal (0.001 mm) program's rounding puts a
# tool centre from its planned position: half a unit on each axis.
_ROUNDING_3_DECIMALS_MM = math.hypot(0.0005, 0.0005)


def word_step_mm(units, decimals):
    """One step of a control's coordinate words, in mm."""
    return (25.4 if units == "inch" else 1.0) * 10.0**-decimals


def _rounding(report):
    """The gouge tolerance that decides a definite gouge no deeper than the
    control's word resolution can make it, or None (#596).

    A posted coordinate is the planned one rounded to the control's words:
    up to half a step on each axis, sqrt(3)/2 steps in all, from the planned
    point. Where that is more than the gouge tolerance, a floor that is the
    part's own surface, posted low, is a definite gouge by rounding alone.
    Only a report of a posted program (``posted_words``: the machine's
    output units and decimals) can say so, and only while the certain depth
    of the deepest gouge is within that distance."""
    words, cell = report.get("posted_words"), report.get("deepest_gouge")
    if words is None or cell is None or not report["gouge"]["definite_cells"]:
        return None
    step = word_step_mm(words["units"], words["decimals"])
    reach = math.sqrt(3) * step / 2
    tolerance = report.get("gouge_tolerance_mm")
    tolerance = report["comparison_tolerance_mm"] if tolerance is None else tolerance
    if reach <= tolerance or cell["gouge_height_mm"][0] > reach:
        return None
    needed = reach
    proof = report.get("sweep_proof")
    if proof is not None and proof.get("surface_error_mm") is not None:
        # And what the same program's tangent walls and floors need
        # (_tangent_bound), with d the whole of that distance: measured on
        # the plate of test_material_prismatic at 0.0001 in, the XY part of
        # it alone (0.0047 mm) left 24 moves unproven and this (0.0053 mm)
        # none.
        e = proof["surface_error_mm"]
        needed = max(needed, e + math.sqrt(2) * (e + reach))
    return dict(
        units=words["units"],
        decimals=words["decimals"],
        step_mm=step,
        reach_mm=reach,
        tolerance_mm=tolerance,
        needed_mm=math.ceil(needed * 1e4) / 1e4,
    )


def rounding_gouge(result):
    """`_rounding` of a gated result's material report, or None."""
    detail = next(iter(result.get("findings") or ()), None)
    if not isinstance(detail, dict) or "gouge" not in detail or "residual" not in detail:
        return None
    return _rounding(detail)


def _tangent_bound(proof, words=None):
    """Which setting decides moves tangent to the part, and why (#495).

    The per-move proof (src/material/sweep_proof.rs, docs/ARCHITECTURE.md)
    shrinks the tool by a = (t - e) / k and grows it by the target's surface
    error e, so a move whose tool touches a wall or floor exactly is proven
    only when e + d < a, d being how far the program's own rounding puts it
    into the part: t > e + k (e + d). k is sqrt(2) for a flat end, the
    common case. That is the gouge tolerance a tangent pass needs; a finer
    target lowers e but not d."""
    e = proof["surface_error_mm"]
    k = math.sqrt(2)
    exact = e + k * e
    rounded = e + k * (e + _ROUNDING_3_DECIMALS_MM)
    at, d = "at 3 decimals", _ROUNDING_3_DECIMALS_MM
    if words is not None and (words["units"], words["decimals"]) != ("mm", 3):
        # Another resolution: d is the farthest a posted point can be from
        # its planned one, half a step on each axis (see _rounding).
        d = math.sqrt(3) * word_step_mm(words["units"], words["decimals"]) / 2
        rounded = e + k * (e + d)
        at = f"at this control's {10.0 ** -words['decimals']:g} {words['units']} words"
    return (
        f". A flat end mill run tangent to the part's wall or floor is proven only above a gouge tolerance of "
        f"e + sqrt(2)(e + d), with this target's surface error e {e:.6f} mm and d the program's rounding into "
        f"the part: {exact:.4f} mm on exact coordinates, {rounded:.4f} mm {at} (d up to "
        f"{d:.5f} mm). MaterialCheck(options=Options(gouge_tolerance_mm=...)) decides those "
        "moves when set at or above that and no deeper than the part may be cut: the proof then shows no move "
        "cuts deeper than it into the part, and a gouge deeper than it stays refused. A move that cuts into the "
        "part stays unproven at any tolerance"
    )


def _definite_gouge(cell, proof, rounding=None):
    if cell is None:
        return "; change the tool, its offset or allowance, or the operation that cuts the part"
    x0, y0, x1, y1 = cell["xy_mm"]
    low, high = cell["gouge_height_mm"]
    text = (
        f"; the program cuts the part {low:.3f} to {high:.3f} mm below its surface at "
        f"X{(x0 + x1) / 2:.3f} Y{(y0 + y1) / 2:.3f} (the deepest cell, X{x0:.3f}..{x1:.3f} Y{y0:.3f}..{y1:.3f})"
    )
    moves = None if proof is None else proof.get("gouge_moves")
    if moves:
        shown = ", ".join(str(m) for m in moves[:8]) + (f" and {len(moves) - 8} more" if len(moves) > 8 else "")
        text += f"; the moves not proven to clear the part that reach that deep there: {shown}"
    if rounding is not None:
        native = 10.0 ** -rounding["decimals"]
        return text + (
            f"; the control's words are written to {native:g} {rounding['units']} ({rounding['step_mm']:g} mm), so a "
            f"posted point is up to {rounding['reach_mm']:.4f} mm from its planned one: more than the gouge tolerance "
            f"of {rounding['tolerance_mm']:g} mm, and this cut is no deeper than that, so the control's resolution "
            f"alone can put it there. MaterialCheck(options=Options(gouge_tolerance_mm={rounding['needed_mm']:.4f})) "
            "or more decides it, where the part may be cut that deep; a deeper cut stays refused. Otherwise change "
            "the tool, its offset or allowance, or the operation that cuts there"
        )
    return text + "; change the tool, its offset or allowance, or the operation that cuts there"


def _cells(summary):
    return f"definite {summary['definite_cells']} cells, possible-only {summary['possible_only_cells']} cells"


def accepted(accept):
    """Validate an ``accept`` argument: a set drawn from uncertain/violation."""
    kinds = frozenset(accept or ())
    if not kinds <= ACCEPTABLE:
        raise ValueError(f"accept takes {sorted(ACCEPTABLE)}, not {sorted(kinds - ACCEPTABLE)}")
    return kinds


def gate(findings, accept):
    """Raise ExportRefused when any finding's status is not accepted."""
    kinds = accepted(accept)
    refused = [f for f in findings if f["status"] not in kinds]
    if refused:
        raise ExportRefused(refused, {f["status"] for f in refused})


def material_status(report, sweep_proof=None):
    """A material report's export status: a definite gouge is a violation; a
    possible gouge or an incomplete analysis is uncertain. Leftover material
    is reported, not refused (a roughing setup leaves its allowance).

    ``sweep_proof``: the run's per-move gouge proof recorded beside the
    report (issue #72). Possible-only gouge cells it decides (every motion
    that touches them proven not to cut deeper than the tolerance into the
    part) are within tolerance; the gouge is clear when it decides all of
    them."""
    gouge = report["gouge"]
    if gouge["definite_cells"]:
        return "violation"
    if not report["complete"]:
        return "uncertain"
    possible = gouge["possible_only_cells"]
    if possible and (sweep_proof is None or sweep_proof["decided_cells"] != possible):
        return "uncertain"
    return "clear"


def unchecked(verification, *, turning=False):
    """The geometric checks this setup did not configure (so not run).

    A lathe setup (``turning``) runs all of its checks always: every move is
    checked as it is planned (and a posted program as it is replayed), the
    insert against the part, bore and chuck, the holder and rapids against the
    stock, and the stock is compared with the part (material)."""
    if turning:
        return ()
    config = verification or {}
    missing = []
    if not config.get("scene"):
        missing.append("scene")
    if not config.get("stock_contact"):
        missing.append("stock_contact")
    if not config.get("material"):
        missing.append("material")
    return tuple(missing)
