import argparse
import subprocess
import sys


ALL_SCENARIOS = [
    "SC1",
    "SC2",
    "SC3",
    "SC4",
]

ALL_STRATEGIES = [
    "baseline-phase1",
    "baseline-phase2",
    "proposal",
]


def run_simulation(
    scenario,
    strategy,
):
    cmd = [
        sys.executable,
        "uuv_detection_simulator.py",
        "--scenario",
        scenario,
        "--strategy",
        strategy,
    ]

    print()
    print("=" * 80)
    print(
        f"SIMULATION | "
        f"{scenario} | "
        f"{strategy}"
    )
    print("=" * 80)

    subprocess.run(
        cmd,
        check=True,
    )


def run_animation(
    scenario,
    save_format,
):
    cmd = [
        sys.executable,
        "simulation_visualizer.py",
        "--scenario",
        scenario,
        "--save",
        save_format,
    ]

    print()
    print("=" * 80)
    print(
        f"ANIMATION | "
        f"{scenario} | "
        f"{save_format.upper()}"
    )
    print("=" * 80)

    subprocess.run(
        cmd,
        check=True,
    )


def main():

    parser = argparse.ArgumentParser(
        description=(
            "Run underwater detection experiments."
        )
    )

    parser.add_argument(
        "--scenario",
        choices=ALL_SCENARIOS,
        help=(
            "Run a single scenario. "
            "Default: all scenarios."
        ),
    )

    parser.add_argument(
        "--strategy",
        choices=ALL_STRATEGIES,
        help=(
            "Run a single strategy. "
            "Default: all strategies."
        ),
    )

    parser.add_argument(
        "--no-animation",
        action="store_true",
        help=(
            "Skip animation generation."
        ),
    )

    parser.add_argument(
        "--animation-format",
        choices=["gif", "mp4", "both"],
        default="both",
        help=(
            "Animation output format. "
            "Default: both."
        ),
    )

    args = parser.parse_args()

    scenarios = (
        [args.scenario]
        if args.scenario
        else ALL_SCENARIOS
    )

    strategies = (
        [args.strategy]
        if args.strategy
        else ALL_STRATEGIES
    )

    #
    # Run simulations
    #
    for scenario in scenarios:
        for strategy in strategies:

            run_simulation(
                scenario,
                strategy,
            )

    #
    # Generate animations
    #
    if not args.no_animation:

        if args.animation_format == "both":
            formats = ["gif", "mp4"]
        else:
            formats = [args.animation_format]

        for scenario in scenarios:
            for fmt in formats:

                run_animation(
                    scenario,
                    fmt,
                )

    print()
    print("=" * 80)
    print("ALL EXPERIMENTS FINISHED")
    print("=" * 80)


if __name__ == "__main__":
    main()