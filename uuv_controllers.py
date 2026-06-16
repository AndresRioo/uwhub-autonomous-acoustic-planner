import numpy as np

from phase2_planner import (
    AcousticModel,
    BathymetryTransect,
    TargetTrack,
    UUVConstraints,
    UUVState,
    plan_phase2,
)


_PHASE2_PLANS = {}


def compute_new_depth_phase1(data, z_u, decision_step):

    # CONSTRAINTS 
    depth_min = int(data["constraints"]["depth_min_m"])  
    depth_max = int(data["constraints"]["depth_max_m"])  
    depth_rate_max = data["constraints"]["max_depth_rate_mps"]

    speed_min = data["constraints"]["speed_min_mps"]  
    speed_max = data["constraints"]["speed_max_mps"]
    turn_rate_max = data["constraints"]["max_turn_rate_degps"]  # degrees per second
    quiet_speed_ref = data["constraints"]["depth_min_m"]

    # FAVORABLE RANGE
    favorable_min = data["svp_guidance"]["favorable_depth_min_m"]
    favorable_max = data["svp_guidance"]["favorable_depth_max_m"]
    
    # CURRENT DEPTH
    original_depth = z_u
    # z_u

    max_delta_z = depth_rate_max * decision_step

    in_range = favorable_min <= z_u <= favorable_max

    # if we are currently in the favorable area, we stay there
    if in_range:
        return z_u
    
    # Need to dive
    if z_u < favorable_min:
        z_u += max_delta_z

    # Need to ascend
    elif z_u > favorable_max:
        z_u -= max_delta_z

    # Enforce limits
    z_u = np.clip(
        z_u,
        depth_min,
        depth_max,
    )

    print(f"Depth changed from {original_depth} to {z_u} (delta {depth_rate_max} * {decision_step})")

    return z_u

def compute_next_state_phase2(
    data,
    x_u,
    y_u,
    z_u,
    speed_u,
    heading_u,
    x_t,
    y_t,
    z_t,
    speed_t,
    heading_t,
    total_time,
    decision_step,
    mission_end=1800,
):
    """Return the next UUV state selected by the adaptive Phase-2 planner.

    The complete target track is known, so the first call builds a plan for the
    remaining mission.  Later calls reuse that plan instead of repeating the
    beam search at every decision step.
    """
    constraints = data["constraints"]
    band = data["band"]
    svp = data["svp_guidance"]
    scenario = data["scenario"]

    scenario_id = scenario.get("scenario_id", "scenario")
    cache_key = (
        float(total_time),
        float(decision_step),
        float(x_u),
        float(y_u),
        float(z_u),
        float(speed_u),
        float(heading_u),
        float(x_t),
        float(y_t),
    )
    cached = _PHASE2_PLANS.get(scenario_id)

    starts_new_phase = cached is None or total_time <= cached["start_time"]
    if cached is None or (starts_new_phase and cached["key"] != cache_key):
        target_heading_rad = np.deg2rad(heading_t)
        target_x0 = x_t - speed_t * np.sin(target_heading_rad) * total_time / 1000.0
        target_y0 = y_t - speed_t * np.cos(target_heading_rad) * total_time / 1000.0

        initial_uuv = UUVState(
            time_s=float(total_time),
            x_km=float(x_u),
            y_km=float(y_u),
            depth_m=float(z_u),
            speed_mps=float(speed_u),
            heading_deg=float(heading_u),
        )
        target = TargetTrack(
            x0_km=float(target_x0),
            y0_km=float(target_y0),
            depth_m=float(z_t),
            speed_mps=float(speed_t),
            heading_deg=float(heading_t),
        )
        acoustic = AcousticModel(
            target_sl_db=float(band["target_SL_dB"]),
            ag_db=float(band["AG_dB"]),
            dt_db=float(band["DT_dB"]),
            alpha_db_per_km=float(band["alpha_dB_per_km"]),
            nl_env_db=float(band["NL_env_dB"]),
            self_noise_a_db=float(band["self_noise_a_dB"]),
            self_noise_b_db_per_mps2=float(band["self_noise_b_dB_per_mps2"]),
            quiet_speed_ref_mps=float(constraints["quiet_speed_ref_mps"]),
            favorable_depth_min_m=float(svp["favorable_depth_min_m"]),
            favorable_depth_max_m=float(svp["favorable_depth_max_m"]),
            adjacent_penalty_db=float(svp["adjacent_penalty_dB"]),
            outside_penalty_db=float(svp["outside_penalty_dB"]),
        )
        uuv_constraints = UUVConstraints(
            speed_min_mps=float(constraints["speed_min_mps"]),
            speed_max_mps=float(constraints["speed_max_mps"]),
            depth_min_m=float(constraints["depth_min_m"]),
            depth_max_m=float(constraints["depth_max_m"]),
            max_depth_rate_mps=float(constraints["max_depth_rate_mps"]),
            max_turn_rate_degps=float(constraints["max_turn_rate_degps"]),
            quiet_speed_ref_mps=float(constraints["quiet_speed_ref_mps"]),
        )
        bathymetry = BathymetryTransect(
            distances_km=np.asarray(data["bathymetry"]["distance_km"], dtype=float),
            water_depths_m=np.asarray(data["bathymetry"]["water_depth_m"], dtype=float),
        )
        plan = plan_phase2(
            initial_uuv=initial_uuv,
            target=target,
            acoustic=acoustic,
            constraints=uuv_constraints,
            bathymetry=bathymetry,
            bathymetry_origin_km=(
                float(scenario["uuv_x0_km"]),
                float(scenario["uuv_y0_km"]),
            ),
            mission_end_s=float(mission_end),
            decision_step_s=float(decision_step),
        )
        cached = {
            "key": cache_key,
            "start_time": float(total_time),
            "plan": plan,
        }
        _PHASE2_PLANS[scenario_id] = cached

    step_index = int(round((total_time - cached["start_time"]) / decision_step))
    if step_index < 0 or step_index >= len(cached["plan"]):
        return x_u, y_u, z_u, speed_u, heading_u

    next_state = cached["plan"][step_index].state
    return (
        next_state.x_km,
        next_state.y_km,
        next_state.depth_m,
        next_state.speed_mps,
        next_state.heading_deg,
    )

def baseline_phase1(data, z_u, decision_step):
    """
    Current baseline method - Don't move
    """

    return z_u



