"""Phase-2 trajectory planner for passive acoustic contact maintenance.

The target trajectory is assumed known and rectilinear.  The planner combines
an analytical acoustic contact radius with a small deterministic beam search
over dynamically feasible UUV controls.  Candidate plans are compared
lexicographically: robust contact, contact, margin, then energy.
"""

from dataclasses import dataclass
import math
from typing import Iterable, List, Sequence, Tuple


@dataclass(frozen=True)
class UUVState:
    time_s: float
    x_km: float
    y_km: float
    depth_m: float
    speed_mps: float
    heading_deg: float


@dataclass(frozen=True)
class TargetTrack:
    x0_km: float
    y0_km: float
    depth_m: float
    speed_mps: float
    heading_deg: float

    def position(self, time_s: float) -> Tuple[float, float]:
        heading = math.radians(self.heading_deg)
        distance_km = self.speed_mps * time_s / 1000.0
        return (
            self.x0_km + distance_km * math.sin(heading),
            self.y0_km + distance_km * math.cos(heading),
        )


@dataclass(frozen=True)
class AcousticModel:
    target_sl_db: float
    ag_db: float
    dt_db: float
    alpha_db_per_km: float
    nl_env_db: float
    self_noise_a_db: float
    self_noise_b_db_per_mps2: float
    favorable_depth_min_m: float
    favorable_depth_max_m: float
    adjacent_penalty_db: float
    outside_penalty_db: float
    quiet_speed_ref_mps: float = 0.5


@dataclass(frozen=True)
class UUVConstraints:
    speed_min_mps: float
    speed_max_mps: float
    depth_min_m: float
    depth_max_m: float
    max_depth_rate_mps: float
    max_turn_rate_degps: float
    quiet_speed_ref_mps: float


@dataclass(frozen=True)
class EnergyModel:
    k_prop: float = 9.7
    k_z: float = 3.6
    k_phi: float = 0.42


@dataclass(frozen=True)
class BathymetryTransect:
    distances_km: Sequence[float]
    water_depths_m: Sequence[float]

    def water_depth(self, distance_km: float) -> float:
        if distance_km <= self.distances_km[0]:
            return float(self.water_depths_m[0])
        if distance_km >= self.distances_km[-1]:
            return float(self.water_depths_m[-1])
        for index in range(1, len(self.distances_km)):
            x1 = self.distances_km[index]
            if distance_km <= x1:
                x0 = self.distances_km[index - 1]
                y0 = self.water_depths_m[index - 1]
                y1 = self.water_depths_m[index]
                weight = (distance_km - x0) / (x1 - x0)
                return float(y0 + weight * (y1 - y0))
        raise RuntimeError("Invalid bathymetry transect")


@dataclass(frozen=True)
class PlannedStep:
    state: UUVState
    target_x_km: float
    target_y_km: float
    range_km: float
    dm_db: float
    contact_radius_km: float
    energy_j: float
    cumulative_energy_j: float


@dataclass(frozen=True)
class _Node:
    state: UUVState
    steps: Tuple[PlannedStep, ...]
    robust_steps: int
    contact_steps: int
    dm_utility: float
    min_dm_db: float
    energy_j: float
    terminal_survival_s: float

    @property
    def rank(self) -> Tuple[float, ...]:
        return (
            self.robust_steps,
            self.contact_steps,
            self.terminal_survival_s,
            self.dm_utility,
            self.min_dm_db,
            -self.energy_j,
        )


def wrap_heading_deg(angle_deg: float) -> float:
    return angle_deg % 360.0


def signed_heading_delta_deg(target_deg: float, current_deg: float) -> float:
    return (target_deg - current_deg + 180.0) % 360.0 - 180.0


def heading_to_deg(dx_km: float, dy_km: float) -> float:
    return wrap_heading_deg(math.degrees(math.atan2(dx_km, dy_km)))


def noise_level_db(model: AcousticModel, speed_mps: float) -> float:
    if speed_mps <= model.quiet_speed_ref_mps:
        nl_self = 0.0
    else:
        nl_self = model.self_noise_a_db + model.self_noise_b_db_per_mps2 * speed_mps**2
    return 10.0 * math.log10(
        10.0 ** (model.nl_env_db / 10.0) + 10.0 ** (nl_self / 10.0)
    )


def svp_penalty_db(model: AcousticModel, depth_m: float) -> float:
    if model.favorable_depth_min_m <= depth_m <= model.favorable_depth_max_m:
        return 0.0
    if (
        model.favorable_depth_min_m - 20.0
        <= depth_m
        <= model.favorable_depth_max_m + 20.0
    ):
        return model.adjacent_penalty_db
    return model.outside_penalty_db


def bathymetry_penalty_db(
    transect: BathymetryTransect,
    transect_distance_km: float,
    uuv_depth_m: float,
    target_depth_m: float,
) -> float:
    clearance_m = transect.water_depth(transect_distance_km) - max(
        uuv_depth_m, target_depth_m
    )
    if clearance_m >= 80.0:
        return 0.0
    if clearance_m >= 40.0:
        return 3.0
    return 6.0


def contact_radius_km(
    model: AcousticModel,
    speed_mps: float,
    p_svp_db: float,
    p_bathy_db: float,
    reserve_db: float = 0.0,
) -> float:
    """Return the largest range satisfying DM >= reserve_db.

    The left side, 20 log10(1000 R) + alpha R, is strictly increasing, so
    bisection is a dependency-free evaluation of the Lambert-W solution.
    """
    available_tl = (
        model.target_sl_db
        - noise_level_db(model, speed_mps)
        + model.ag_db
        - model.dt_db
        - p_svp_db
        - p_bathy_db
        - reserve_db
    )

    def loss(range_km: float) -> float:
        return 20.0 * math.log10(max(1000.0 * range_km, 1.0)) + (
            model.alpha_db_per_km * range_km
        )

    low, high = 0.001, 1.0
    if available_tl < loss(low):
        return 0.0
    while loss(high) <= available_tl and high < 10000.0:
        high *= 2.0
    for _ in range(60):
        middle = 0.5 * (low + high)
        if loss(middle) <= available_tl:
            low = middle
        else:
            high = middle
    return low


def detection_margin_db(
    model: AcousticModel,
    range_km: float,
    speed_mps: float,
    p_svp_db: float,
    p_bathy_db: float,
) -> float:
    tl_db = (
        20.0 * math.log10(max(1000.0 * range_km, 1.0))
        + model.alpha_db_per_km * range_km
        + p_svp_db
        + p_bathy_db
    )
    return (
        model.target_sl_db
        - tl_db
        - noise_level_db(model, speed_mps)
        + model.ag_db
        - model.dt_db
    )


def maneuver_energy_j(
    previous: UUVState,
    speed_mps: float,
    depth_m: float,
    heading_deg: float,
    dt_s: float,
    energy: EnergyModel,
) -> float:
    delta_heading_rad = math.radians(
        abs(signed_heading_delta_deg(heading_deg, previous.heading_deg))
    )
    return (
        dt_s * energy.k_prop * speed_mps**3
        + energy.k_z * abs(depth_m - previous.depth_m)
        + energy.k_phi * delta_heading_rad
    )


def relative_contact_exit_time_s(
    uuv: UUVState,
    target: TargetTrack,
    contact_radius_km_value: float,
) -> float:
    """Analytical exit time from a constant-radius contact disk."""
    tx, ty = target.position(uuv.time_s)
    target_heading = math.radians(target.heading_deg)
    uuv_heading = math.radians(uuv.heading_deg)
    rx, ry = tx - uuv.x_km, ty - uuv.y_km
    vx = (
        target.speed_mps * math.sin(target_heading)
        - uuv.speed_mps * math.sin(uuv_heading)
    ) / 1000.0
    vy = (
        target.speed_mps * math.cos(target_heading)
        - uuv.speed_mps * math.cos(uuv_heading)
    ) / 1000.0
    a = vx * vx + vy * vy
    b = 2.0 * (rx * vx + ry * vy)
    c = rx * rx + ry * ry - contact_radius_km_value**2
    if c > 0.0:
        return 0.0
    if a < 1e-15:
        return math.inf
    discriminant = max(0.0, b * b - 4.0 * a * c)
    return max(0.0, (-b + math.sqrt(discriminant)) / (2.0 * a))


def _unique(values: Iterable[float], precision: int = 8) -> List[float]:
    unique = {}
    for value in values:
        unique[round(float(value), precision)] = float(value)
    return list(unique.values())


def _candidate_depths(
    state: UUVState,
    target: TargetTrack,
    model: AcousticModel,
    constraints: UUVConstraints,
    dt_s: float,
) -> List[float]:
    max_change = constraints.max_depth_rate_mps * dt_s
    low = max(constraints.depth_min_m, state.depth_m - max_change)
    high = min(constraints.depth_max_m, state.depth_m + max_change)
    desired = (
        state.depth_m,
        low,
        high,
        model.favorable_depth_min_m,
        0.5 * (model.favorable_depth_min_m + model.favorable_depth_max_m),
        model.favorable_depth_max_m,
        target.depth_m,
    )
    return sorted(_unique(min(high, max(low, value)) for value in desired))


def _candidate_speeds(constraints: UUVConstraints) -> List[float]:
    return sorted(
        _unique(
            (
                constraints.speed_min_mps,
                constraints.quiet_speed_ref_mps,
                0.5 * (constraints.quiet_speed_ref_mps + constraints.speed_max_mps),
                constraints.speed_max_mps,
            )
        )
    )


def _candidate_headings(
    state: UUVState,
    target: TargetTrack,
    constraints: UUVConstraints,
    dt_s: float,
    remaining_s: float,
) -> List[float]:
    desired = [state.heading_deg, target.heading_deg]
    for lookahead_s in (dt_s, 3.0 * dt_s, remaining_s):
        tx, ty = target.position(state.time_s + max(dt_s, lookahead_s))
        desired.append(heading_to_deg(tx - state.x_km, ty - state.y_km))

    max_turn = constraints.max_turn_rate_degps * dt_s
    feasible = []
    for heading in desired:
        delta = signed_heading_delta_deg(heading, state.heading_deg)
        delta = min(max(delta, -max_turn), max_turn)
        feasible.append(wrap_heading_deg(state.heading_deg + delta))
    return _unique(feasible, precision=5)


def plan_phase2(
    initial_uuv: UUVState,
    target: TargetTrack,
    acoustic: AcousticModel,
    constraints: UUVConstraints,
    bathymetry: BathymetryTransect,
    bathymetry_origin_km: Tuple[float, float] = None,
    mission_end_s: float = 1800.0,
    decision_step_s: float = 60.0,
    reserve_db: float = 3.0,
    beam_width: int = 120,
    energy: EnergyModel = EnergyModel(),
) -> List[PlannedStep]:
    """Plan the complete known Phase-2 horizon.

    Bathymetry distance follows the simulation convention: UUV horizontal
    displacement from its mission-start position.
    """
    if bathymetry_origin_km is None:
        bathymetry_origin_km = (initial_uuv.x_km, initial_uuv.y_km)

    # Each node represents one feasible partial control sequence over the
    # known target trajectory.  Its accumulated metrics implement the
    # lexicographic objective: robust contact, contact duration, acoustic
    # quality, and finally maneuver energy.
    initial = _Node(
        state=initial_uuv,
        steps=(),
        robust_steps=0,
        contact_steps=0,
        dm_utility=0.0,
        min_dm_db=math.inf,
        energy_j=0.0,
        terminal_survival_s=0.0,
    )
    beam = [initial]

    # The finite horizon is divided into fixed decision intervals, as in a
    # simplified model-predictive controller (MPC).
    number_of_steps = int(math.ceil((mission_end_s - initial_uuv.time_s) / decision_step_s))

    for _ in range(max(0, number_of_steps)):
        expanded = []
        for node in beam:
            dt_s = min(decision_step_s, mission_end_s - node.state.time_s)
            if dt_s <= 0.0:
                expanded.append(node)
                continue
            remaining_s = mission_end_s - node.state.time_s

            # Discretize the admissible control space.  Depth candidates favor
            # the acoustic layer, speed candidates span quiet to maximum speed,
            # and heading candidates lead the known future target track.  All
            # candidates respect depth-rate and turn-rate constraints.
            for depth_m in _candidate_depths(
                node.state, target, acoustic, constraints, dt_s
            ):
                for speed_mps in _candidate_speeds(constraints):
                    for heading_deg in _candidate_headings(
                        node.state, target, constraints, dt_s, remaining_s
                    ):
                        # Propagate the UUV with a constant command over one
                        # decision interval using the horizontal kinematic model.
                        heading_rad = math.radians(heading_deg)
                        distance_km = speed_mps * dt_s / 1000.0
                        next_state = UUVState(
                            time_s=node.state.time_s + dt_s,
                            x_km=node.state.x_km + distance_km * math.sin(heading_rad),
                            y_km=node.state.y_km + distance_km * math.cos(heading_rad),
                            depth_m=depth_m,
                            speed_mps=speed_mps,
                            heading_deg=heading_deg,
                        )

                        # Since the target track is known and rectilinear, its
                        # future position can be evaluated exactly at this step.
                        # The 3-D range includes vertical separation in km.
                        tx, ty = target.position(next_state.time_s)
                        range_km = math.sqrt(
                            (tx - next_state.x_km) ** 2
                            + (ty - next_state.y_km) ** 2
                            + ((target.depth_m - depth_m) / 1000.0) ** 2
                        )

                        # Evaluate the propagation environment selected by the
                        # candidate depth: SVP rewards the favorable layer, while
                        # bathymetry penalizes insufficient bottom clearance.
                        p_svp = svp_penalty_db(acoustic, depth_m)
                        transect_distance = math.hypot(
                            next_state.x_km - bathymetry_origin_km[0],
                            next_state.y_km - bathymetry_origin_km[1],
                        )
                        p_bathy = bathymetry_penalty_db(
                            bathymetry,
                            transect_distance,
                            depth_m,
                            target.depth_m,
                        )

                        # DM measures instantaneous detectability.  The contact
                        # radius is the analytical "detection bubble" boundary
                        # obtained by solving DM(R) = 0 through bisection.
                        dm_db = detection_margin_db(
                            acoustic, range_km, speed_mps, p_svp, p_bathy
                        )
                        radius_km = contact_radius_km(
                            acoustic, speed_mps, p_svp, p_bathy, reserve_db=0.0
                        )

                        # Account for the cubic propulsion cost and the linear
                        # depth/heading maneuver costs before comparing plans.
                        step_energy = maneuver_energy_j(
                            node.state,
                            speed_mps,
                            depth_m,
                            heading_deg,
                            dt_s,
                            energy,
                        )
                        total_energy = node.energy_j + step_energy

                        # Estimate how long contact would survive if the current
                        # relative velocities remained constant.  This is the
                        # code-level counterpart of maximizing the remaining
                        # chord through the target's detection bubble.
                        survival_s = relative_contact_exit_time_s(
                            next_state, target, radius_km
                        )
                        step = PlannedStep(
                            state=next_state,
                            target_x_km=tx,
                            target_y_km=ty,
                            range_km=range_km,
                            dm_db=dm_db,
                            contact_radius_km=radius_km,
                            energy_j=step_energy,
                            cumulative_energy_j=total_energy,
                        )
                        expanded.append(
                            _Node(
                                state=next_state,
                                steps=node.steps + (step,),

                                # A reserve margin is preferred to fragile
                                # threshold contact; DM >= 0 still counts as
                                # valid contact when no robust option exists.
                                robust_steps=node.robust_steps + int(dm_db >= reserve_db),
                                contact_steps=node.contact_steps + int(dm_db >= 0.0),

                                # Clip DM utility so extreme margins cannot
                                # dominate the primary contact-duration goals.
                                dm_utility=node.dm_utility + min(10.0, max(-10.0, dm_db)),
                                min_dm_db=min(node.min_dm_db, dm_db),
                                energy_j=total_energy,
                                terminal_survival_s=min(remaining_s, survival_s),
                            )
                        )

        # Beam-search pruning retains only the most promising partial plans.
        # Ranking is lexicographic, so energy acts as a tie-breaker after
        # robust contact, contact time, survival, and acoustic margin.
        beam = sorted(expanded, key=lambda node: node.rank, reverse=True)[:beam_width]

    # Return the complete control sequence associated with the best surviving
    # node; calculate_position.py applies one planned state per decision step.
    return list(max(beam, key=lambda node: node.rank).steps) if beam else []
