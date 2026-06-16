import sys
import numpy as np
import matplotlib.pyplot as plt
from scenario_manager import Database, Scenario
import os
import json
from pathlib import Path
from PIL import Image
import argparse
from matplotlib.animation import (
    FuncAnimation,
    FFMpegWriter,
)

# colors
C_SMART = "#1a8f63"   # adaptive
C_BASE  = "#6b7884"   # baseline
C_TGT   = "#d98a00"   # target
C_CYAN  = "#0e7fa6"   # accent
C_BAND  = "#bfe3d2"   # favorable band fill
C_INK   = "#16242f"   # main text
C_MUTE  = "#5a6b78"   # secondary text/labels
C_BG    = "#ffffff"   # figure background
C_PANEL = "#f4f7fa"   # panel background
C_GRID  = "#d6dee6"   # gridlines / rings
C_EDGE  = "#c2ccd6"   # panel & box edges
C_BOXBG = "#ffffff"   # value-box background


def load_data(scenario_id):
    """Reads data saved from script.py for both proposal and baseline strategies."""

    # Paths to the generated JSON files based on the output structure of script.py
    proposal_file = f"simulation/data/{scenario_id}_proposal_data.json"
    baseline_file  = f"simulation/data/{scenario_id}_baseline-phase2_data.json"
    
    if not os.path.exists(proposal_file) or not os.path.exists(baseline_file):
        raise FileNotFoundError(
            f"Missing data files for {scenario_id}"
        )

    with open(proposal_file, "r") as f:
        smart_data = json.load(f)
        
    with open(baseline_file, "r") as f:
        base_data = json.load(f)

    # Extract lengths to handle simulations that stopped early due to detection
    len_smart = len(smart_data["drone"]["x"])
    len_base = len(base_data["drone"]["x"])
    max_len = max(len_smart, len_base)

    # Generate time array based on the 60-second decision_step from script.py
    t = [i * 60 for i in range(max_len)]

    # Helper function to pad lists with their last value if a simulation ended early
    def pad_list(lst, target_len):
        if not lst: 
            return []
        return lst + [lst[-1]] * (target_len - len(lst))

    # --- Extract and pad SMART (adaptive/proposal) drone data ---
    s_drone = smart_data["drone"]
    s_x = pad_list(s_drone["x"], max_len)
    s_y = pad_list(s_drone["y"], max_len)
    s_heading = pad_list(s_drone["heading"], max_len)
    s_speed = pad_list(s_drone["speed"], max_len)
    s_depth = pad_list(s_drone["depth"], max_len)
    s_margin = pad_list(s_drone["margin"], max_len)

    # --- Extract and pad BASELINE drone data ---
    b_drone = base_data["drone"]
    b_x = pad_list(b_drone["x"], max_len)
    b_y = pad_list(b_drone["y"], max_len)
    b_heading = pad_list(b_drone["heading"], max_len)
    b_speed = pad_list(b_drone["speed"], max_len)
    b_depth = pad_list(b_drone["depth"], max_len)
    b_margin = pad_list(b_drone["margin"], max_len)
    first_detection_time = base_data["first_detection_time_s"]


    # --- Extract TARGET data ---
    # Take the target path from whichever simulation ran longer to ensure a complete track
    target_src = smart_data["target"] if len_smart >= len_base else base_data["target"]
    t_x = pad_list(target_src["x"], max_len)
    t_y = pad_list(target_src["y"], max_len)
    t_heading = pad_list(target_src["heading"], max_len)
    t_speed = pad_list(target_src["speed"], max_len)
    t_depth = pad_list(target_src["depth"], max_len)

    scenario = Scenario(scenario_id)
    db = Database()
    svp = db.get_svp_guidance(scenario.svp_id)
    fav_min = svp["favorable_depth_min_m"]
    fav_max = svp["favorable_depth_max_m"]


    return dict(
        t=t,
        s_x=s_x, s_y=s_y, s_heading=s_heading, s_speed=s_speed, s_depth=s_depth, s_margin=s_margin,
        b_x=b_x, b_y=b_y, b_heading=b_heading, b_speed=b_speed, b_depth=b_depth, b_margin=b_margin,
        t_x=t_x, t_y=t_y, t_heading=t_heading, t_speed=t_speed, t_depth=t_depth,
        fav_min=fav_min,
        fav_max=fav_max,
        first_detection_time=first_detection_time
    )


def first_contact(margin):
    for i, mm in enumerate(margin):
        if mm >= 0:
            return i
    return -1


def heading_to_uv(heading_deg, length):
    """heading (0=North, clockwise) -> (dx=East, dy=North)."""
    a = np.radians(heading_deg)
    return length * np.sin(a), length * np.cos(a)


def boat_marker(heading_deg):
    """
    Return a matplotlib marker Path shaped like a slim top-down boat hull.
    Rotated so the bow points along `heading_deg` (0=North, clockwise).
    """
    from matplotlib.path import Path as MplPath
    from matplotlib.transforms import Affine2D

    # slim, slightly elongated hull pointing North (bow up)
    hull = [
        [0.00,  1.25],   # bow tip
        [0.22,  0.55],
        [0.27, -0.30],
        [0.24, -0.85],   # right stern corner
        [-0.24, -0.85],  # left stern corner
        [-0.27, -0.30],
        [-0.22,  0.55],
        [0.00,  1.25],
    ]
    codes = [MplPath.MOVETO] + [MplPath.LINETO] * (len(hull) - 2) + [MplPath.CLOSEPOLY]
    tr = Affine2D().rotate_deg(-heading_deg)
    return MplPath(tr.transform(np.array(hull)), codes)


def make_picture(D, scenario_id):
    plt.rcParams.update({
        "figure.facecolor": C_BG, "axes.facecolor": C_PANEL,
        "axes.edgecolor": C_EDGE, "axes.labelcolor": C_MUTE,
        "xtick.color": C_MUTE, "ytick.color": C_MUTE,
        "text.color": C_INK, "font.size": 10, "axes.titlecolor": C_INK,
    })
    fig = plt.figure(figsize=(13, 6.2))
    fig.suptitle(f"Challenge III — Scenario {scenario_id}",
                 fontsize=15, fontweight="bold", color=C_INK)
    gs = fig.add_gridspec(1, 3, width_ratios=[1.1, 1, 1], wspace=0.28,
                          left=0.05, right=0.985, top=0.88, bottom=0.12)
    ax_loc = fig.add_subplot(gs[0, 0])
    ax_dep = fig.add_subplot(gs[0, 1])
    ax_mar = fig.add_subplot(gs[0, 2])
    
    fdt = D.get("first_detection_time", -1)
    fdt_valid = (fdt is not None and fdt >= 0)
    
    # ---- LOCATION AND SPEED ----
    ax_loc.set_title("LOCATION AND SPEED", loc="left", fontweight="bold")
    allx = D["s_x"] + D["b_x"] + D["t_x"]
    ally = D["s_y"] + D["b_y"] + D["t_y"]
    m = max(2.0, max(abs(min(allx)), abs(max(allx)), abs(min(ally)), abs(max(ally))) * 1.15)
    ax_loc.set_xlim(-m, m); ax_loc.set_ylim(-m, m); ax_loc.set_aspect("equal")
    
    # Subtle radial range rings
    for rr in np.linspace(m / 3, m, 3):
        ax_loc.add_patch(plt.Circle((0, 0), rr, fill=False, color=C_GRID, lw=0.8, zorder=0))

    ax_loc.axhline(0, color=C_EDGE, lw=1)
    ax_loc.axvline(0, color=C_EDGE, lw=1)
    ax_loc.text(0, m * 0.93, "N", ha="center", color=C_MUTE, fontweight="bold")
    ax_loc.text(m * 0.93, 0, "E", va="center", color=C_MUTE, fontweight="bold")
    ax_loc.text(0, -m * 0.96, "S", ha="center", color=C_MUTE, fontweight="bold")
    ax_loc.text(-m * 0.95, 0, "W", va="center", color=C_MUTE, fontweight="bold")
    ax_loc.set_xlabel("km (East →)"); ax_loc.set_ylabel("km (North →)")
    
    (tr_s,) = ax_loc.plot([], [], color=C_SMART, lw=1.2, alpha=0.5)
    (tr_b,) = ax_loc.plot([], [], color=C_BASE, lw=1.2, alpha=0.5)
    (tr_t,) = ax_loc.plot([], [], color=C_TGT, lw=1.2, alpha=0.5)
    
    pt_s = ax_loc.scatter([], [], s=90, color=C_SMART, zorder=5, edgecolor="#0d5c3f", linewidth=0.8, label="adaptive")
    pt_b = ax_loc.scatter([], [], s=80, color=C_BASE, zorder=5, edgecolor="#4a5560", linewidth=0.6, label="baseline")
    pt_t = ax_loc.scatter([], [], s=300, facecolor="none", zorder=6, marker=boat_marker(0), edgecolor=C_TGT, linewidth=1.6, label="target (boat)")
    
    q_s = ax_loc.quiver([0], [0], [0], [0], color=C_SMART, scale=1, scale_units="xy", angles="xy", width=0.012, zorder=4)
    q_b = ax_loc.quiver([0], [0], [0], [0], color=C_BASE, scale=1, scale_units="xy", angles="xy", width=0.012, zorder=4)
    q_t = ax_loc.quiver([0], [0], [0], [0], color=C_TGT, scale=1, scale_units="xy", angles="xy", width=0.012, zorder=4)
    
    ax_loc.legend(loc="upper right", facecolor=C_BOXBG, edgecolor=C_EDGE, labelcolor=C_INK, fontsize=9, borderpad=1.0, labelspacing=1.1, handletextpad=0.9, borderaxespad=0.8, framealpha=0.95)
    txt_loc = ax_loc.text(0.02, 0.02, "", transform=ax_loc.transAxes, fontsize=8.5, color=C_INK, va="bottom",
                          bbox=dict(boxstyle="round,pad=0.4", fc=C_BOXBG, ec=C_EDGE))

    # ---- DEPTH ----
    ax_dep.set_title("DEPTH", loc="left", fontweight="bold")
    tmin = np.array(D["t"]) / 60.0
    # --- Safe x-limit check ---
    t_start = tmin[0]
    t_end = tmin[-1]
    if t_start == t_end:
        t_end += 1.0  # Add a 1-minute visual buffer so Matplotlib doesn't crash
    # --------------------------
    ax_dep.set_xlim(t_start, t_end)
    dmax = max(max(D["s_depth"]), max(D["b_depth"]), max(D["t_depth"])) * 1.15
    ax_dep.set_ylim(dmax, 0)
    ax_dep.set_xlabel("minutes"); ax_dep.set_ylabel("depth (m)")
    ax_dep.axhspan(D["fav_min"], D["fav_max"], color=C_BAND, alpha=0.5)
    ax_dep.text(tmin[0] + 0.3, D["fav_min"] - dmax * 0.03, f"favorable band {D['fav_min']}-{D['fav_max']} m", color=C_SMART, fontsize=8)
    
    # Adding vertical dashed line for Depth chart
    if fdt_valid:
        fdt_min = fdt / 60.0
        ax_dep.axvline(fdt_min, color=C_TGT, linestyle="--", lw=1.5, alpha=0.8)
        ax_dep.text(fdt_min + 0.2, dmax * 0.95, "first detection", color=C_TGT, fontsize=8, rotation=90, va="top")

    (dl_s,) = ax_dep.plot([], [], color=C_SMART, lw=2.5)
    (dl_b,) = ax_dep.plot([], [], color=C_BASE, lw=2.5, ls=(0, (6, 4)))
    (dl_t,) = ax_dep.plot([], [], color=C_TGT, lw=2.0, ls=(0, (2, 2)))
    dp_s = ax_dep.scatter([], [], s=70, color=C_SMART, zorder=5, edgecolor="white", linewidth=0.6)
    dp_b = ax_dep.scatter([], [], s=60, color=C_BASE, zorder=5)
    dp_t = ax_dep.scatter([], [], s=90, color=C_TGT, zorder=5, edgecolor="#8a5800", linewidth=0.8)
    txt_dep = ax_dep.text(0.02, 0.02, "", transform=ax_dep.transAxes, fontsize=8.5, color=C_INK, va="bottom",
                          bbox=dict(boxstyle="round,pad=0.4", fc=C_BOXBG, ec=C_EDGE))

    # ---- DETECTION MARGIN ----
    ax_mar.set_title("DETECTION MARGIN", loc="left", fontweight="bold")
    ax_mar.set_xlim(t_start, t_end)
    lo = min(min(D["s_margin"]), min(D["b_margin"])) - 3
    hi = max(max(D["s_margin"]), max(D["b_margin"])) + 3
    ax_mar.set_ylim(lo, hi)
    ax_mar.set_xlabel("minutes"); ax_mar.set_ylabel("margin (dB)")
    ax_mar.axhline(0, color=C_MUTE, lw=1.4, ls=(0, (4, 4)), alpha=0.9)
    ax_mar.text(tmin[-1], 0.4, "threshold (0 dB)", ha="right", color=C_MUTE, fontsize=8, alpha=0.95)
    
    # Adding vertical dashed line for Detection Margin chart
    if fdt_valid:
        fdt_min = fdt / 60.0
        ax_mar.axvline(fdt_min, color=C_TGT, linestyle="--", lw=1.5, alpha=0.8)
        ax_mar.text(fdt_min + 0.2, hi - (hi-lo)*0.05, "first detection", color=C_TGT, fontsize=8, rotation=90, va="top")

    (ml_s,) = ax_mar.plot([], [], color=C_SMART, lw=3)
    (ml_b,) = ax_mar.plot([], [], color=C_BASE, lw=3, ls=(0, (6, 4)))
    mp_s = ax_mar.scatter([], [], s=70, color=C_SMART, zorder=5, edgecolor="white", linewidth=0.6)
    mp_b = ax_mar.scatter([], [], s=60, color=C_BASE, zorder=5)
    txt_mar = ax_mar.text(0.02, 0.02, "", transform=ax_mar.transAxes, fontsize=8.5, color=C_INK, va="bottom",
                          bbox=dict(boxstyle="round,pad=0.4", fc=C_BOXBG, ec=C_EDGE))

    A = dict(
        tr_s=tr_s, tr_b=tr_b, tr_t=tr_t, pt_s=pt_s, pt_b=pt_b, pt_t=pt_t,
        q_s=q_s, q_b=q_b, q_t=q_t, txt_loc=txt_loc,
        dl_s=dl_s, dl_b=dl_b, dl_t=dl_t, dp_s=dp_s, dp_b=dp_b, dp_t=dp_t, txt_dep=txt_dep,
        ml_s=ml_s, ml_b=ml_b, mp_s=mp_s, mp_b=mp_b, txt_mar=txt_mar,
    )
    return fig, A, tmin, ax_loc


def animate(
    scenario_id,
    save=None,
):
    D = load_data(scenario_id)
    fig, A, tmin, ax_loc = make_picture(D, scenario_id)

    N = len(D["t"])
    empty = np.empty((0, 2))

    vmax = max(max(D["s_speed"]), max(D["b_speed"]), max(D["t_speed"]), 0.1)
    xlim = abs(np.array(ax_loc.get_xlim())).max()
    vscale = (xlim * 0.45) / vmax

    def set_quiver(q, x, y, heading, speed):
        dx, dy = heading_to_uv(heading, speed * vscale)
        q.set_offsets([[x, y]])
        q.set_UVC(np.array([dx]), np.array([dy]))

    def init():
        for k in ("tr_s", "tr_b", "tr_t", "dl_s", "dl_b", "dl_t", "ml_s", "ml_b"):
            A[k].set_data([], [])
        for k in ("pt_s", "pt_b", "pt_t", "dp_s", "dp_b", "dp_t", "mp_s", "mp_b"):
            A[k].set_offsets(empty)
        for k in ("txt_loc", "txt_dep", "txt_mar"):
            A[k].set_text("")
        return list(A.values())

    def update(n):
        k = n + 1
        # LOCATION
        A["tr_s"].set_data(D["s_x"][:k], D["s_y"][:k])
        A["tr_b"].set_data(D["b_x"][:k], D["b_y"][:k])
        A["tr_t"].set_data(D["t_x"][:k], D["t_y"][:k])
        A["pt_s"].set_offsets([[D["s_x"][n], D["s_y"][n]]])
        A["pt_b"].set_offsets([[D["b_x"][n], D["b_y"][n]]])
        A["pt_t"].set_offsets([[D["t_x"][n], D["t_y"][n]]])
        # rotate the boat marker to follow the target heading
        A["pt_t"].set_paths([boat_marker(D["t_heading"][n])])
        set_quiver(A["q_s"], D["s_x"][n], D["s_y"][n], D["s_heading"][n], D["s_speed"][n])
        set_quiver(A["q_b"], D["b_x"][n], D["b_y"][n], D["b_heading"][n], D["b_speed"][n])
        set_quiver(A["q_t"], D["t_x"][n], D["t_y"][n], D["t_heading"][n], D["t_speed"][n])
        A["txt_loc"].set_text(
            f"adaptive: {D['s_heading'][n]:.0f}°  {D['s_speed'][n]:.1f} m/s\n"
            f"baseline: {D['b_heading'][n]:.0f}°  {D['b_speed'][n]:.1f} m/s\n"
            f"target:   {D['t_heading'][n]:.0f}°  {D['t_speed'][n]:.1f} m/s")
        # DEPTH
        A["dl_s"].set_data(tmin[:k], D["s_depth"][:k])
        A["dl_b"].set_data(tmin[:k], D["b_depth"][:k])
        A["dl_t"].set_data(tmin[:k], D["t_depth"][:k])
        A["dp_s"].set_offsets([[tmin[n], D["s_depth"][n]]])
        A["dp_b"].set_offsets([[tmin[n], D["b_depth"][n]]])
        A["dp_t"].set_offsets([[tmin[n], D["t_depth"][n]]])
        A["txt_dep"].set_text(
            f"adaptive: {D['s_depth'][n]:.0f} m\n"
            f"baseline: {D['b_depth'][n]:.0f} m\n"
            f"target:   {D['t_depth'][n]:.0f} m")
        # MARGIN
        A["ml_s"].set_data(tmin[:k], D["s_margin"][:k])
        A["ml_b"].set_data(tmin[:k], D["b_margin"][:k])
        A["mp_s"].set_offsets([[tmin[n], D["s_margin"][n]]])
        A["mp_b"].set_offsets([[tmin[n], D["b_margin"][n]]])
        sm = D["s_margin"][n]; bm = D["b_margin"][n]
        A["txt_mar"].set_text(
            f"adaptive: {sm:+.1f} dB ({'DETECTED' if sm >= 0 else 'no'})\n"
            f"baseline: {bm:+.1f} dB ({'DETECTED' if bm >= 0 else 'no'})")
        return list(A.values())

    animations_dir = (
        Path("./simulation/animations")
        / scenario_id
    )

    animations_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    if save in ("gif", "both"):

        
        init()
        imgs = []
        for n in range(N):
            update(n)
            fig.canvas.draw()
            imgs.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())).convert("RGB"))
        
        output_path = (
            animations_dir
            / "proposal_vs_baseline.gif"
        )

        imgs[0].save(
            output_path,
            save_all=True,
            append_images=imgs[1:],
            duration=200,
            loop=0,
        )

        print(f"Animation saved: {output_path}")

    ani = FuncAnimation(
        fig,
        update,
        init_func=init,
        frames=N,
        interval=200,
        blit=False,
        repeat=False,
    )

    if save in ("mp4", "both"):

        output_path = (
            animations_dir
            / "proposal_vs_baseline.mp4"
        )

        writer = FFMpegWriter(
            fps=5,
            bitrate=1800,
        )

        ani.save(
            output_path,
            writer=writer,
            dpi=130,
        )

        print(
            f"Animation saved: {output_path}"
        )


    if save is None:
        plt.show()


    return ani


if __name__ == "__main__":

    parser = argparse.ArgumentParser(
        description=(
            "Generate animated visualizations for "
            "UUV detection simulations."
        )
    )

    parser.add_argument(
        "--scenario",
        choices=["SC1", "SC2", "SC3", "SC4"],
        default="SC4",
        help="Scenario to visualize.",
    )

    parser.add_argument(
        "--save",
        choices=["gif", "mp4", "both"],
        default=None,
        help=(
            "Save animation to disk instead of "
            "displaying it interactively."
        ),
    )

    args = parser.parse_args()

    animate(
        scenario_id=args.scenario,
        save=args.save,
    )