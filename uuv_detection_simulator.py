import scenario_manager
from scenario_manager import Scenario, Database
import numpy as np

from acoustic_model import *
from simulation_plots import *
from uuv_controllers import *
from uuv_controllers import *
import json

import argparse
import os


class NpEncoder(json.JSONEncoder):
    def default(self, obj):
        if isinstance(obj, np.integer):
            return int(obj)
        if isinstance(obj, np.floating):
            return float(obj)
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        return super(NpEncoder, self).default(obj)



def main():

    db = Database()

    parser = argparse.ArgumentParser()

    # flag for selecting the scenario
    parser.add_argument(
        "--scenario",
        choices=["SC1", "SC2", "SC3", "SC4"],
        help="Run a single scenario."
    )

    # flag for selecting the implemented methods 
    parser.add_argument(
        "--strategy",
        choices=["baseline-phase1", "baseline-phase2", "proposal"],
        default="proposal",
        help="Depth control strategy to use."
    )

    args = parser.parse_args()

    if args.scenario:
        scenarios = [args.scenario]
    else:
        scenarios = ["SC1", "SC2", "SC3", "SC4"]


    simulation_summary = []

    for scenario_id  in scenarios:

        # Load all the data for selected Scenario
        scenario = Scenario(scenario_id) # Change for each scenario

        # All the files filtered with scenario data related 
        data = {
            "band": db.get_band(scenario.band_id),  #  Table 1. 
            "constraints": db.get_constraints(), # Table 2.
            "scenario": vars(scenario),           # Table 3.
            "track": db.get_track(scenario.track_id),  # Table 4
            "svp_guidance": db.get_svp_guidance(scenario.svp_id),  # Table 6.
            "svp_profile": db.get_svp_profile(scenario.svp_id),  # Table 5. 
            "bathymetry": db.get_bathymetry(scenario.bathymetry_id), # Table 7.
        }

        first_detection_time = None
        first_detection_range_km = None
        first_detection_distance_m = None
        first_detection_depth_m = None
        first_detection_dm = None

        # METRICS AND PLOT HISTORY
        # Everything stored here is dumped to JSON and reused by plots

        # Simulation histories used for plotting and JSON export
        time_history = []
        dm_history = []
        range_history = []

        # uuv
        uuv_x_history = []
        uuv_y_history = []
        depth_history = []
        uuv_speed_history = []
        uuv_heading_history = []
        uuv_depth_rate_history = []
        
        # target
        target_x_history = []
        target_y_history = []
        target_depth_history = []
        target_depth_rate_history = []
        target_speed_history = []
        target_heading_history = []

        # energy consumption
        energy_total_history = []
        energy_forward_history = []
        energy_depth_history = []
        energy_heading_history = []
                


        # INITIAL CONDITIONS
        # Phase 1 starts from the scenario initial state and evolves
        # every decision_step seconds.

        # Initial UUV state
        x_u = scenario.uuv_x0_km
        y_u = scenario.uuv_y0_km
        z_u = scenario.uuv_depth0_m
        heading_u = scenario.uuv_heading0_deg
        speed_u = scenario.uuv_speed0_mps

        # Initial target state
        x_t = data["track"]["target_x0_km"]
        y_t = data["track"]["target_y0_km"]
        z_t = data["track"]["target_depth_m"]
        v_t = data["track"]["target_speed_mps"]
        heading_t = data["track"]["target_heading_deg"]

        # CONSTRAINTS 
        depth_max = int(data["constraints"]["depth_max_m"])  

        detected = False  # True after the first successful detection

        # each x time the uuv does a step (in seconds)
        decision_step = 60
        total_time = 0
        total_distance_m = 0

        uuv_current_depth_rate = 0.0
        target_current_depth_rate = 0.0
        phase  = 1 
        # Phase 1: only depth adaptation.
        # Phase 2: full 3D maneuvering (x, y, z, speed, heading).

        # MAIN SIMULATION LOOP
        # One iteration = one autonomous decision (60 s)
        while total_time < 1800: # Whole mision time limit is 1800 s

            # Previous state used to compute maneuver energy
            old_x_u = x_u
            old_y_u = y_u
            old_z_u = z_u
            old_heading_u = heading_u
            old_speed_u = speed_u

            if total_time > 600 and phase == 1: # no phase 2, as the target wasn't identified
                print("PHASE 1 SURPASSED TIME LIMIT, ENDING THE SCENARIO ")
                break 

            # ACOUSTIC MODEL
            # Current 3D separation between the UUV and the target.
            R_km = compute_range_km(
                x_u,     # fixed value (phase 1 only)
                y_u,     # fixed value (phase 1 only)
                z_u,
                x_t,
                y_t,
                z_t,     # fixed value (always)
            )

            # Ambient + self-noise model
            NL = compute_noise_level(
                data["band"]["NL_env_dB"],
                data["band"]["self_noise_a_dB"],
                data["band"]["self_noise_b_dB_per_mps2"],
                data["constraints"]["quiet_speed_ref_mps"],
                speed_u, # Threshold with "quiet_speed_ref_mps" , below the value --> no sound
            )

            # COMPUTE P_SVP : Sound-speed profile penalty based on the current receiver depth.
            # Equation 
            # 0 dB inside favorable depth band; 
            # adjacent_penalty_dB if receiver depth is within 20 m of that band; 
            # outside_penalty_dB otherwise
            depth_in_range = data["svp_guidance"]["favorable_depth_min_m"] <= z_u and data["svp_guidance"]["favorable_depth_max_m"] >= z_u
            depth_in_adjacent_range = data["svp_guidance"]["favorable_depth_min_m"] - 20 < z_u and data["svp_guidance"]["favorable_depth_max_m"] + 20 > z_u
            
            if depth_in_range:
                P_svp = 0
            elif depth_in_adjacent_range:
                P_svp = data["svp_guidance"]["adjacent_penalty_dB"]
            else: 
                P_svp = data["svp_guidance"]["outside_penalty_dB"]

            # Bathymetry penalty derived from bottom clearance.
            # Shallower clearance increases acoustic propagation losses.

            # Equation
            # Bottom_clearance = water_depth_along_path - max(z_u, z_t). 
            # P_bathy = 0 dB if clearance >= 80 m; 
            # 3 dB if 40-79 m; 
            # 6 dB if < 40 m
        
            # Horizontal displacement from the deployment point along the transect.
            bathymetry_distance_km = np.sqrt(
                (x_u - scenario.uuv_x0_km)**2 +
                (y_u - scenario.uuv_y0_km)**2
            )

            # Points need to be interpolated 
            water_depth = np.interp(
                bathymetry_distance_km,    
                data["bathymetry"]["distance_km"],
                data["bathymetry"]["water_depth_m"]
            )

            clearance = water_depth - max(z_u, data["track"]["target_depth_m"])

            if clearance >= 80: 
                P_bathy = 0
            elif clearance >= 40: 
                P_bathy = 3
            else:
                P_bathy = 6

            # Acoustic propagation loss
            TL = compute_transmission_loss(
                R_km,
                data["band"]["alpha_dB_per_km"],
                P_svp=P_svp,      
                P_bathy=P_bathy,   
            )

            # Determine whether detection is possible (DM).
            DM = compute_detection_margin(
                data["band"]["target_SL_dB"],
                TL,
                NL,
                data["band"]["AG_dB"],
                data["band"]["DT_dB"],
            )

            # Summary of the detection pipeline
            print(
                f"t={total_time:3d}s "
                f"R={R_km:.2f} km "
                f"P_svp={P_svp:.1f} "
                f"P_bathy={P_bathy:.1f} "
                f"TL={TL:.1f} "
                f"NL={NL:.1f} "
                f"DM={DM:.1f}"
            )
                    
            # track metrics for plotting after the detection try
            time_history.append(total_time)
            dm_history.append(DM)
            range_history.append(R_km)

            # drone data
            uuv_x_history.append(x_u)
            uuv_y_history.append(y_u)
            depth_history.append(z_u)
            uuv_depth_rate_history.append(uuv_current_depth_rate)
            uuv_speed_history.append(speed_u)
            uuv_heading_history.append(heading_u)

            # target data
            target_x_history.append(x_t)
            target_y_history.append(y_t)
            target_depth_history.append(z_t)
            target_depth_rate_history.append(target_current_depth_rate)
            target_speed_history.append(v_t)
            target_heading_history.append(heading_t)

            # First acoustic contact marks the transition to Phase 2.
            if DM >= 0 and phase == 1: 

                detected = True
                phase = 2

                print()
                print("=" * 50)
                print("FIRST DETECTION FOUND")
                print(f"Depth = {z_u} m")
                print(f"DM = {DM:.2f} dB")
                print(f"Total distance traveled = {total_distance_m}")
                print("=" * 50)
                print()

                first_detection_time = total_time
                first_detection_range_km = R_km
                first_detection_distance_m = total_distance_m
                first_detection_depth_m = z_u
                first_detection_dm = DM


            # ======= DRONE UUV MOVEMENT =======
            if args.strategy == "baseline-phase1":
                if phase == 1:
                    z_u = baseline_phase1(data, z_u, decision_step)
            elif args.strategy == "baseline-phase2":
                if phase == 1:
                    z_u = compute_new_depth_phase1(data, z_u, decision_step)
                if phase == 2:

                    heading_u_rad = np.deg2rad(heading_u)

                    # update the uuv position
                    x_u += speed_u * np.sin(heading_u_rad) * decision_step/1000
                    y_u += speed_u * np.cos(heading_u_rad) * decision_step/1000

            else: # our proposal

                if phase == 1:
                    z_u = compute_new_depth_phase1(data, z_u, decision_step)
                if phase == 2:
                    x_u, y_u, z_u, speed_u, heading_u = compute_next_state_phase2(
                        data,
                        x_u,
                        y_u,
                        z_u,
                        speed_u,
                        heading_u,
                        x_t,
                        y_t,
                        z_t,
                        v_t,
                        heading_t,
                        total_time,
                        decision_step,
                    )

            # ======= TARGET MOVEMENT ==========
            
            # heading
            heading_t_rad = np.deg2rad(heading_t)

            # update the target position
            x_t += v_t * np.sin(heading_t_rad) * decision_step/1000
            y_t += v_t * np.cos(heading_t_rad) * decision_step/1000
        
            # sum up total time and distance
            total_time += decision_step
            horizontal_distance_m = 1000 * np.hypot(
                x_u - old_x_u,
                y_u - old_y_u,
            )

            vertical_distance_m = abs(z_u - old_z_u)

            total_distance_m += np.hypot(
                horizontal_distance_m,
                vertical_distance_m,
            )

            # Calculate depth rate (positive means descending)
            uuv_current_depth_rate = (z_u - old_z_u) / decision_step
            target_current_depth_rate = 0 # by challenge simplifying assumption

            # Energy consumption : Estimate maneuver energy for the current decision step (J)
            total_energy_consumption = 0

            # constant factors 
            kprop = 9.7
            kz = 3.6
            kfi = 0.42

            rotation_deg = (
                (heading_u - old_heading_u + 180)
                % 360
            ) - 180

            rotation_diff = np.deg2rad(
                abs(rotation_deg)
            )

            effective_speed_mps = horizontal_distance_m / decision_step

            energy_forward = decision_step * kprop * effective_speed_mps**3  # Energy from forward velocity
            energy_depth = kz * abs((old_z_u - z_u))                         # Energy from vertical velocity
            energy_heading = kfi * abs(rotation_diff)                        # Energy from rotation

            total_energy_consumption = energy_forward + energy_depth + energy_heading

            energy_total_history.append(total_energy_consumption)
            energy_forward_history.append(energy_forward)
            energy_depth_history.append(energy_depth)
            energy_heading_history.append(energy_heading)



        if not detected:

            failure_reason = (
                f"DM remained below zero up to depth {depth_max} m"
            )

            print()
            print("=" * 50)
            print("NO DETECTION FOUND")
            print("=" * 50)
            print()

        else:
            failure_reason = (
                f"SUCCESS in detection"
            )


        # Scenario-level performance indicators.
        dm_history = np.array(dm_history)
        average_dm_history = np.mean(dm_history)
        number_of_steps_with_contact = np.sum(dm_history > 0)
        time_of_contact = number_of_steps_with_contact * decision_step

        # save data and plots
        simulation_summary.append({
            "scenario": scenario.scenario_id,
            "detected": detected,

            "time_s": total_time,
            "depth_m": z_u,
            "range_km": R_km,
            "dm_db": DM,
            "distance_m": total_distance_m,

            "first_detection_time_s": first_detection_time,
            "first_detection_depth_m": first_detection_depth_m,
            "first_detection_range_km": first_detection_range_km,
            "first_detection_distance_m": first_detection_distance_m,
            "first_detection_dm_db": first_detection_dm,
        })


        # Persist the full simulation history for later analysis and plotting in a JSON file
        run_data = {
            "drone": {
                "x": uuv_x_history,
                "y": uuv_y_history,
                "heading": uuv_heading_history,
                "speed": uuv_speed_history,
                "depth": depth_history,
                "depth_rate": uuv_depth_rate_history,
                "margin": dm_history
            },
            "target": {
                "x": target_x_history,
                "y": target_y_history,
                "heading": target_heading_history,
                "speed": target_speed_history,
                "depth": target_depth_history,
                "depth_rate": target_depth_rate_history,
            },
            "total_energy_consumption":{
                    "total": energy_total_history,
                    "forward": energy_forward_history,
                    "depth": energy_depth_history,
                    "heading": energy_heading_history,
            },
            "first_detection_time_s": first_detection_time,
            "first_detection_depth_m": first_detection_depth_m,
            "average_dm_history": average_dm_history,
            "time_of_contact": time_of_contact
        }
        
        filename = f"simulation/data/{scenario.scenario_id}_{args.strategy}_data.json"
        os.makedirs(os.path.dirname(filename), exist_ok=True)
        with open(filename, "w") as f:
            json.dump(run_data, f, indent=4, cls=NpEncoder)

        # Generate all figures associated with the current run.
        plot_dm_vs_depth(
            scenario_id=f"{scenario.scenario_id}_{args.strategy}",
            scenario_name=scenario.scenario_name,
            depth_history=depth_history,
            dm_history=dm_history,
            detected=detected,
            failure_reason=failure_reason,
        )

        plot_simulation_metrics(
            scenario_id=f"{scenario.scenario_id}_{args.strategy}",
            scenario_name=scenario.scenario_name,
            time_history=time_history,
            depth_history=depth_history,
            range_history=range_history,
            dm_history=dm_history,
            target_x_history=target_x_history,
            target_y_history=target_y_history,
            uuv_x_history=uuv_x_history,
            uuv_y_history=uuv_y_history,
        )

        plot_energy_metrics(
            scenario_id=f"{scenario.scenario_id}_{args.strategy}",
            scenario_name=scenario.scenario_name,
            time_history=time_history,
            energy_total_history=energy_total_history,
        )


    # First-detection statistics across all executed scenarios.
    print()
    print("=" * 100)
    print("FINAL SUMMARY")
    print("=" * 100)


    for r in simulation_summary:

        status = (
            "SUCCESS"
            if r["first_detection_time_s"] is not None
            else "FAIL"
        )

        if status == "SUCCESS":

            print(
                f"{r['scenario']:4s} | "
                f"{status:7s} | "
                f"t={r['first_detection_time_s']:4d}s | "
                f"depth={r['first_detection_depth_m']:6.1f} m | "
                f"range={r['first_detection_range_km']:6.2f} km | "
                f"distance_travelled={r['first_detection_distance_m']/1000:6.2f} km | "   # distance made 
                f"DM={r['first_detection_dm_db']:7.2f} dB"
            )

        else:
            print(
                f"{r['scenario']:4s} | FAIL"
            )


    print()
    print("=" * 100)
    print("FINAL STATE SUMMARY")
    print("=" * 100)

    for r in simulation_summary:

        status = (
            "SUCCESS"
            if r["dm_db"] >= 0
            else "FAIL"
        )

        print(
            f"{r['scenario']:4s} | "
            f"{status:7s} | "
            f"t={r['time_s']:4d}s | "
            f"depth={r['depth_m']:6.1f} m | "
            f"range={r['range_km']:6.2f} km | "
            f"distance_travelled={r['distance_m']/1000:6.2f} km | "
            f"DM={r['dm_db']:7.2f} dB"
        )
        
if __name__ == "__main__":
    main()


