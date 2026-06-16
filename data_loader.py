import pandas as pd
from pathlib import Path

DATA_DIR = Path("./data")

def load_bands():
    return pd.read_csv(DATA_DIR / "bands.csv")

def load_bathymetry_transects():
    return pd.read_csv(DATA_DIR / "bathymetry_transects.csv")

def load_equations():
    return pd.read_csv(DATA_DIR / "equations.csv")

def load_scenarios():
    return pd.read_csv(DATA_DIR / "scenarios.csv")

def load_svp_guidance():
    return pd.read_csv(DATA_DIR / "svp_guidance.csv")

def load_svp_profiles():
    return pd.read_csv(DATA_DIR / "svp_profiles.csv")

def load_target_tracks():
    return pd.read_csv(DATA_DIR / "target_tracks.csv")

def load_uuv_constraints():
    return pd.read_csv(DATA_DIR / "uuv_constraints.csv")