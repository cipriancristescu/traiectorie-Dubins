from pathlib import Path

from dubins_core import Waypoint
from planner import plan_route
from visualization import plot_comparison, plot_length_vs_radius, plot_plan


def _format_list(values: list[object]) -> str:
    return "[" + ", ".join(str(value) for value in values) + "]"


def save_results_summary(plans: dict[float, object], output_dir: str = "output") -> Path:
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)
    file_path = output_path / "results_summary.csv"

    with file_path.open("w", encoding="utf-8") as file:
        file.write("radius,tsp_method,order,total_length,segment_types,segment_lengths\n")
        for radius, plan in plans.items():
            segment_types = [segment.path_type for segment in plan.segments]
            segment_lengths = [f"{segment.length:.2f}" for segment in plan.segments]
            file.write(
                f"{radius},"
                f"{plan.tsp_method},"
                f"\"{_format_list(plan.order)}\","
                f"{plan.total_length:.2f},"
                f"\"{_format_list(segment_types)}\","
                f"\"{_format_list(segment_lengths)}\"\n"
            )
    return file_path


def _constraint_text(radius: float) -> str:
    if radius <= 2.0:
        return "mai mici"
    return "mai mari"


def main() -> None:
    waypoints = [
        Waypoint(0.0, 0.0, 20.0),
        Waypoint(2.0, 5.0, 80.0),
        Waypoint(6.0, 4.0, 135.0),
        Waypoint(8.0, -1.0, 210.0),
        Waypoint(4.0, -4.0, 270.0),
        Waypoint(-1.5, -3.0, 330.0),
        Waypoint(-3.0, 2.0, 45.0),
    ]
    radii = [1.0, 2.0, 4.0, 6.0]
    plans = {}

    for radius in radii:
        plan = plan_route(waypoints, radius, step_size=0.05)
        plans[radius] = plan
        plot_plan(plan, radius)

        segment_types = [segment.path_type for segment in plan.segments]
        print(f"Pentru raza {radius}, robotul are constrangeri {_constraint_text(radius)} de virare.")
        print(f"Ordinea aleasa este {plan.order}, folosind metoda TSP: {plan.tsp_method}.")
        print(f"Lungimea totala a traiectoriei este {plan.total_length:.2f}.")
        print(f"Primitivele folosite sunt {segment_types}.")
        print("-" * 50)

    summary_path = save_results_summary(plans)
    comparison_path = plot_comparison(plans)
    length_plot_path = plot_length_vs_radius(plans)
    print(f"Rezumat CSV salvat in: {summary_path}")
    print(f"Figura comparativa salvata in: {comparison_path}")
    print(f"Grafic lungime vs raza salvat in: {length_plot_path}")


if __name__ == "__main__":
    main()
