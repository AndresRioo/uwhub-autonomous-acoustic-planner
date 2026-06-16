from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np


# Root folder for all generated simulation figures
PLOTS_ROOT = Path("./simulation/plots")


def plot_dm_vs_depth(
    scenario_id,
    scenario_name,
    depth_history,
    dm_history,
    detected,
    failure_reason=None,
):
    """
    Plot detection margin as a function of UUV depth and highlight
    whether the scenario achieved first detection.
    """

    plots_dir = PLOTS_ROOT / scenario_id
    plots_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    if detected:

        title = (
            f"{scenario_name}\n"
            f"FIRST DETECTION ACHIEVED"
        )

    else:

        title = (
            f"{scenario_name}\n"
            f"NO DETECTION - {failure_reason}"
        )

    plt.figure(figsize=(12, 6))

    plt.plot(
        depth_history,
        dm_history,
        marker="o",
    )

    # plt.axhline(
    #     y=0,
    #     linestyle="--",
    # )

    plt.xlabel("UUV Depth [m]")
    plt.ylabel("Detection Margin [dB]")
    plt.title(title)

    plt.grid(True)

    output_path = plots_dir / "dm_vs_depth.png"

    plt.savefig(
        output_path,
        bbox_inches="tight",
        dpi=300,
    )

    plt.close()

    print(f"Plot saved: {output_path}")



def plot_simulation_metrics(
    scenario_id,
    scenario_name,
    time_history,
    depth_history,
    range_history,
    dm_history,
    target_x_history,
    target_y_history,
    uuv_x_history,
    uuv_y_history,
):
    """
    Generate the main simulation visualizations.

    1) Depth vs Time
    Shows the evolution of UUV depth.

    2) Detection Margin vs Time
    Shows the evolution of acoustic conditions.
    DM >= 0 indicates successful detection.

    3) Range vs Time
    Shows the separation between the UUV and the target.

    4) Geometry XY
    Shows the trajectories of both the target and the UUV,
    including start/end positions and their final separation.
    """

    plots_dir = PLOTS_ROOT / scenario_id
    plots_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    # ==========================================================
    # DEPTH VS TIME
    # ==========================================================
    fig, ax = plt.subplots(figsize=(10, 6))

    ax.plot(
        time_history,
        depth_history,
        marker="o",
        linewidth=2,
        markersize=3,
    )

    ax.set_title(
        f"{scenario_id} - {scenario_name}\nUUV Depth vs Time"
    )
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Depth [m]")
    ax.grid(True)

    # Oceanographic convention
    ax.invert_yaxis()

    fig.savefig(
        plots_dir / "depth_vs_time.png",
        dpi=300,
        bbox_inches="tight",
    )
    plt.close(fig)

    # ==========================================================
    # DETECTION MARGIN VS TIME
    # ==========================================================
    fig, ax = plt.subplots(figsize=(10, 6))

    ax.plot(
        time_history,
        dm_history,
        marker="o",
        linewidth=2,
        markersize=3,
    )

    ax.axhline(
        y=0,
        linestyle="--",
        linewidth=2,
    )

    ax.set_title(
        f"{scenario_id} - {scenario_name}\nDetection Margin vs Time"
    )
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Detection Margin [dB]")
    ax.grid(True)

    fig.savefig(
        plots_dir / "dm_vs_time.png",
        dpi=300,
        bbox_inches="tight",
    )
    plt.close(fig)

    # ==========================================================
    # RANGE VS TIME
    # ==========================================================
    fig, ax = plt.subplots(figsize=(10, 6))

    ax.plot(
        time_history,
        range_history,
        marker="o",
        linewidth=2,
    )

    ax.set_title(
        f"{scenario_id} - {scenario_name}\nTarget Range vs Time"
    )
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Range [km]")
    ax.grid(True)

    fig.savefig(
        plots_dir / "range_vs_time.png",
        dpi=300,
        bbox_inches="tight",
    )
    plt.close(fig)

    # ==========================================================
    # XY GEOMETRY
    # ==========================================================
    fig, ax = plt.subplots(figsize=(8, 8))

    # Target trajectory
    ax.plot(
        target_x_history,
        target_y_history,
        marker="o",
        linewidth=2,
        markersize=3,
        color="tab:red",
        label="Target",
    )

    # UUV trajectory
    ax.plot(
        uuv_x_history,
        uuv_y_history,
        marker="o",
        linewidth=2,
        markersize=3,
        color="tab:blue",
        label="UUV",
    )

    # Target start/end
    ax.scatter(
        target_x_history[0],
        target_y_history[0],
        color="tab:red",
        s=120,
        marker="s",
        label="Target Start",
    )

    ax.scatter(
        target_x_history[-1],
        target_y_history[-1],
        color="tab:red",
        s=120,
        marker="*",
        label="Target End",
    )

    # UUV start/end
    ax.scatter(
        uuv_x_history[0],
        uuv_y_history[0],
        color="tab:blue",
        s=120,
        marker="s",
        label="UUV Start",
    )

    ax.scatter(
        uuv_x_history[-1],
        uuv_y_history[-1],
        color="tab:blue",
        s=120,
        marker="*",
        label="UUV End",
    )

    # Optional: line joining final positions
    ax.plot(
        [uuv_x_history[-1], target_x_history[-1]],
        [uuv_y_history[-1], target_y_history[-1]],
        linestyle="--",
        markersize=3,
        linewidth=2,
        color="gray",
        alpha=0.7,
    )

    ax.annotate(
        "",
        xy=(target_x_history[-1], target_y_history[-1]),
        xytext=(target_x_history[-2], target_y_history[-2]),
        arrowprops=dict(
            arrowstyle="->",
            color="tab:red",
            lw=2,
        ),
    )

    ax.annotate(
        "",
        xy=(uuv_x_history[-1], uuv_y_history[-1]),
        xytext=(uuv_x_history[-2], uuv_y_history[-2]),
        arrowprops=dict(
            arrowstyle="->",
            color="tab:blue",
            lw=2,
        ),
    )

    ax.set_title(
        f"{scenario_id} - {scenario_name}\nUUV and Target Trajectories"
    )
    ax.set_xlabel("X [km]")
    ax.set_ylabel("Y [km]")
    ax.grid(True)
    ax.axis("equal")
    ax.legend()

    fig.savefig(
        plots_dir / "geometry_xy.png",
        dpi=300,
        bbox_inches="tight",
    )

    plt.close(fig)

    print(f"Plots saved in: {plots_dir}")


def plot_energy_metrics(
    scenario_id,
    scenario_name,
    time_history,
    energy_total_history,
):
    """
    Generate per-step and cumulative energy consumption plots for
    the complete mission.
    """

    plots_dir = PLOTS_ROOT / scenario_id
    plots_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig, ax = plt.subplots(
        figsize=(10, 6)
    )

    ax.plot(
        time_history,
        energy_total_history,
        marker="o",
        linewidth=2,
    )

    ax.set_title(
        f"{scenario_id} - {scenario_name}\n"
        f"Energy Consumption per Step"
    )

    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Energy [J]")
    ax.grid(True)

    fig.savefig(
        plots_dir / "energy_per_step.png",
        dpi=300,
        bbox_inches="tight",
    )

    plt.close(fig)

    cumulative_energy = np.cumsum(
        energy_total_history
    )

    fig, ax = plt.subplots(
        figsize=(10, 6)
    )

    ax.plot(
        time_history,
        cumulative_energy,
        marker="o",
        linewidth=2,
    )

    ax.set_title(
        f"{scenario_id} - {scenario_name}\n"
        f"Cumulative Energy Consumption"
    )

    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Cumulative Energy [J]")
    ax.grid(True)

    fig.savefig(
        plots_dir / "cumulative_energy.png",
        dpi=300,
        bbox_inches="tight",
    )

    plt.close(fig)

    print(
        f"Energy plots saved in: {plots_dir}"
    )