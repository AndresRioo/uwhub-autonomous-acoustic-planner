import numpy as np
import pandas as pd
import data_loader


"""
Loads the raw CSV datasets and provides scenario-specific views.

Each scenario only stores a set of IDs. This module resolves those
IDs and returns the corresponding band, target track, SVP and
bathymetry data needed by the simulator.

"""


class Scenario:
    """
    scenario_id
    scenario_name

    band_id
    track_id
    svp_id
    bathymetry_id

    uuv_x0_km
    uuv_y0_km

    uuv_depth0_m
    uuv_speed0_mps
    uuv_heading0_deg
    """
    def __init__(self, scenario_id):

        self.load_scenario(scenario_id)


    def load_scenario(self, scenario_id):

        scenarios = data_loader.load_scenarios()

        row = scenarios.loc[
            scenarios["scenario_id"] == scenario_id
        ].iloc[0]

        self.scenario_id = row["scenario_id"]
        self.scenario_name = row["scenario_name"]

        self.band_id = row["band_id"]
        self.track_id = row["track_id"]
        self.svp_id = row["svp_id"]
        self.bathymetry_id = row["bathymetry_id"]

        self.uuv_x0_km = row["uuv_x0_km"]
        self.uuv_y0_km = row["uuv_y0_km"]

        self.uuv_depth0_m = row["uuv_depth0_m"]
        self.uuv_speed0_mps = row["uuv_speed0_mps"]
        self.uuv_heading0_deg = row["uuv_heading0_deg"]



class Database:

    def __init__(self):

        self.bands = data_loader.load_bands()
        self.svp_profiles = data_loader.load_svp_profiles()
        self.svp_guidance = data_loader.load_svp_guidance()
        self.tracks = data_loader.load_target_tracks()
        self.bathymetry = data_loader.load_bathymetry_transects()
        self.constraints = data_loader.load_uuv_constraints()


    def get_band(self, band_id) -> pd.Series:
        """
        band_id
        frequency_hz
        description
        target_SL_dB
        AG_dB
        DT_dB
        alpha_dB_per_km
        NL_env_dB
        self_noise_a_dB
        self_noise_b_dB_per_mps2
        """
        return self.bands[
            self.bands["band_id"] == band_id
        ].iloc[0]


    def get_track(self, track_id) -> pd.Series:
        """
        track_id
        bathymetry_id
        target_x0_km
        target_y0_km
        target_heading_deg
        target_speed_mps
        target_depth_m
        notes
        """
        return self.tracks[
            self.tracks["track_id"] == track_id
        ].iloc[0]


    def get_svp_guidance(self, svp_id) -> pd.Series:
        """
        svp_id
        favorable_depth_min_m
        favorable_depth_max_m
        adjacent_penalty_dB
        outside_penalty_dB
        interpretation
        """
        return self.svp_guidance[
            self.svp_guidance["svp_id"] == svp_id
        ].iloc[0]


    def get_svp_profile(self, svp_id) -> pd.DataFrame:
        """
        svp_id
        depth_m
        sound_speed_mps
        """
        return self.svp_profiles[
            self.svp_profiles["svp_id"] == svp_id
        ]

    def get_bathymetry(self, bathymetry_id) -> pd.DataFrame:
        """
        bathymetry_id
        description
        distance_km
        water_depth_m
        """
        return self.bathymetry[
            self.bathymetry["bathymetry_id"] == bathymetry_id
        ]


    def get_constraints(self) -> pd.Series:
        """
        uuv_id
        speed_min_mps
        speed_max_mps
        depth_min_m
        depth_max_m
        max_depth_rate_mps
        max_turn_rate_degps
        quiet_speed_ref_mps
        """
        return self.constraints.iloc[0]
    

if __name__ == "__main__":

    db = Database()
    scenario = Scenario("SC2")

    data = {
        "band": db.get_band(scenario.band_id),  #  Table 1. 
        "constraints": db.get_constraints(), # Table 2.
        "scenario": vars(scenario),           # Table 3.
        "track": db.get_track(scenario.track_id),  # Table 4
        "svp_guidance": db.get_svp_guidance(scenario.svp_id),  # Table 6.
        "svp_profile": db.get_svp_profile(scenario.svp_id),  # Table 5. 
        "bathymetry": db.get_bathymetry(scenario.bathymetry_id), # Table 7.
    }

    for name, value in data.items():
        print(f"\n===== {name.upper()} =====")
        print(value)

    print("Gather a single columns")
    print(data["band"]["self_noise_a_dB"])  # table name (from above) + column name
    print("\n")

    print(data["bathymetry"])