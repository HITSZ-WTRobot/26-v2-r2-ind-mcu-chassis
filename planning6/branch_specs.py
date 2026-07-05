"""Pure Python branch metadata used by verification and plotting."""

from __future__ import annotations

from dataclasses import dataclass

from config import trajectory_name
from geometry import CORRIDORS, Rect, footprint_aabb_over_corridor


@dataclass(frozen=True)
class PhaseSpec:
    corridor_name: str
    nodes: int


@dataclass(frozen=True)
class BranchSpec:
    suffix: str
    trajectory_indices: tuple[int, ...]
    phases: tuple[PhaseSpec, ...]
    anchors: dict[str, tuple[float, float, float, float]]


BRANCHES: tuple[BranchSpec, ...] = (
    BranchSpec(
        suffix="upper_finish",
        trajectory_indices=(0,),
        phases=(
            PhaseSpec("start_descend", 34),
            PhaseSpec("upper_shift", 34),
            PhaseSpec("mid_descend", 42),
        ),
        anchors={},
    ),
    BranchSpec(
        suffix="lower_finish",
        trajectory_indices=(1,),
        phases=(
            PhaseSpec("start_descend", 34),
            PhaseSpec("upper_shift", 34),
            PhaseSpec("lower_descend", 76),
        ),
        anchors={},
    ),
)


def branches_for_trajectory(trajectory_idx: int) -> tuple[BranchSpec, ...]:
    return tuple(branch for branch in BRANCHES if trajectory_idx in branch.trajectory_indices)


def branch_by_suffix(suffix: str) -> BranchSpec:
    for branch in BRANCHES:
        if branch.suffix == suffix:
            return branch
    raise KeyError(f"unknown branch suffix: {suffix}")


def initial_guess_points_for_branch(suffix: str) -> list[tuple[str, float, float, float, float]]:
    branch = branch_by_suffix(suffix)
    return [(name, *state) for name, state in branch.anchors.items()]


def certify_start_corridors(start_idx: int, branch: BranchSpec | None = None) -> list[str]:
    branches = (branch,) if branch is not None else BRANCHES
    messages: list[str] = []
    for branch_spec in branches:
        for phase in branch_spec.phases:
            corridor = CORRIDORS[phase.corridor_name]
            x_low, x_high, y_low, y_high = footprint_aabb_over_corridor(corridor)
            cert = corridor.certificate
            margins = (
                x_low - cert.x_min,
                cert.x_max - x_high,
                y_low - cert.y_min,
                cert.y_max - y_high,
            )
            min_margin = min(margins)
            if min_margin <= 1e-4:
                raise ValueError(
                    f"{trajectory_name(start_idx)} {branch_spec.suffix} corridor "
                    f"{phase.corridor_name} not certified: min clearance {min_margin:.6f} m"
                )
            messages.append(
                f"{trajectory_name(start_idx)} {branch_spec.suffix} {phase.corridor_name}: "
                f"footprint inside {cert.name}, min clearance {min_margin:.3f} m"
            )
        for from_phase, to_phase in zip(branch_spec.phases, branch_spec.phases[1:]):
            from_corridor = CORRIDORS[from_phase.corridor_name]
            to_corridor = CORRIDORS[to_phase.corridor_name]
            x_min = max(from_corridor.x_min, to_corridor.x_min)
            x_max = min(from_corridor.x_max, to_corridor.x_max)
            y_min = max(from_corridor.y_min, to_corridor.y_min)
            y_max = min(from_corridor.y_max, to_corridor.y_max)
            yaw_min = max(from_corridor.yaw_min_deg, to_corridor.yaw_min_deg)
            yaw_max = min(from_corridor.yaw_max_deg, to_corridor.yaw_max_deg)
            if x_min > x_max or y_min > y_max or yaw_min > yaw_max:
                raise ValueError(
                    f"{trajectory_name(start_idx)} {branch_spec.suffix} transition "
                    f"{from_phase.corridor_name}->{to_phase.corridor_name} has no overlap"
                )
            transition = type(from_corridor)(
                name=f"{from_phase.corridor_name}_to_{to_phase.corridor_name}",
                x_min=x_min,
                x_max=x_max,
                y_min=y_min,
                y_max=y_max,
                yaw_min_deg=yaw_min,
                yaw_max_deg=yaw_max,
                certificate=_transition_certificate(from_corridor.certificate, to_corridor.certificate),
            )
            x_low, x_high, y_low, y_high = footprint_aabb_over_corridor(transition)
            cert = transition.certificate
            margins = (
                x_low - cert.x_min,
                cert.x_max - x_high,
                y_low - cert.y_min,
                cert.y_max - y_high,
            )
            min_margin = min(margins)
            if min_margin <= 1e-4:
                raise ValueError(
                    f"{trajectory_name(start_idx)} {branch_spec.suffix} transition "
                    f"{transition.name} not certified: min clearance {min_margin:.6f} m"
                )
            messages.append(
                f"{trajectory_name(start_idx)} {branch_spec.suffix} {transition.name}: "
                f"transition footprint inside {cert.name}, min clearance {min_margin:.3f} m"
            )
    return messages


def _transition_certificate(a: Rect, b: Rect) -> Rect:
    x_min = max(a.x_min, b.x_min)
    x_max = min(a.x_max, b.x_max)
    y_min = max(a.y_min, b.y_min)
    y_max = min(a.y_max, b.y_max)
    if x_min <= x_max and y_min <= y_max:
        return Rect(f"{a.name}_and_{b.name}", x_min, x_max, y_min, y_max)
    return b
