from pathlib import Path

import matplotlib.pyplot as plt
import math

from planner import PlanResult


def _prepare_output_dir(output_dir: str | Path) -> Path:
    path = Path(output_dir)
    path.mkdir(parents=True, exist_ok=True)
    return path


def _heading_vector(heading: float, scale: float) -> tuple[float, float]:
    # Heading-ul este in conventie NED: 0 = nord, 90 = est.
    angle = math.radians(90 - heading)
    return math.cos(angle) * scale, math.sin(angle) * scale


def _draw_waypoints(axis, plan: PlanResult, arrow_scale: float = 0.55) -> None:
    for visit_index, waypoint in enumerate(plan.ordered_waypoints):
        original_index = plan.order[visit_index]
        dx, dy = _heading_vector(waypoint.heading, arrow_scale)
        axis.scatter(waypoint.x, waypoint.y, c="black", s=45, zorder=3)
        axis.arrow(
            waypoint.x,
            waypoint.y,
            dx,
            dy,
            head_width=0.16,
            head_length=0.22,
            length_includes_head=True,
            color="darkorange",
            linewidth=1.2,
            zorder=4,
        )
        axis.text(
            waypoint.x + 0.12,
            waypoint.y + 0.12,
            f"P{original_index}/vizita {visit_index}",
            fontsize=9,
            weight="bold",
        )


def plot_plan(
    plan: PlanResult,
    turn_radius: float,
    output_dir: str | Path = "output",
) -> Path:
    output_path = _prepare_output_dir(output_dir)
    file_path = output_path / f"traiectorie_raza_{turn_radius:g}.png"

    plt.figure(figsize=(9, 7))
    axis = plt.gca()
    axis.plot(plan.trajectory_points[:, 0], plan.trajectory_points[:, 1], "b-", linewidth=2, label="Traiectorie Dubins")
    _draw_waypoints(axis, plan)

    for segment in plan.segments:
        axis.plot(segment.points[0, 0], segment.points[0, 1], "go", markersize=4)
        axis.plot(segment.points[-1, 0], segment.points[-1, 1], "ro", markersize=4)

    plt.title(f"Raza minima = {turn_radius:g}, lungime totala = {plan.total_length:.2f}")
    plt.xlabel("x")
    plt.ylabel("y")
    plt.axis("equal")
    plt.grid(True, alpha=0.35)
    plt.legend()
    plt.tight_layout()
    plt.savefig(file_path, dpi=160)
    plt.close()
    return file_path


def plot_comparison(
    plans: dict[float, PlanResult],
    output_dir: str | Path = "output",
) -> Path:
    output_path = _prepare_output_dir(output_dir)
    file_path = output_path / "comparatie_raze.png"

    cols = 2
    rows = (len(plans) + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(12, 5 * rows))
    axes_list = axes.flatten() if hasattr(axes, "flatten") else [axes]

    for axis, (turn_radius, plan) in zip(axes_list, plans.items()):
        axis.plot(plan.trajectory_points[:, 0], plan.trajectory_points[:, 1], linewidth=2)
        _draw_waypoints(axis, plan, arrow_scale=0.45)
        axis.set_title(f"R = {turn_radius:g}, L = {plan.total_length:.2f}")
        axis.set_xlabel("x")
        axis.set_ylabel("y")
        axis.axis("equal")
        axis.grid(True, alpha=0.35)

    for axis in axes_list[len(plans):]:
        axis.axis("off")

    fig.suptitle("Comparatie traiectorii Dubins pentru raze minime diferite", fontsize=14)
    fig.tight_layout()
    fig.savefig(file_path, dpi=160)
    plt.close(fig)
    return file_path


def plot_length_vs_radius(
    plans: dict[float, PlanResult],
    output_dir: str | Path = "output",
) -> Path:
    output_path = _prepare_output_dir(output_dir)
    file_path = output_path / "lungime_vs_raza.png"

    radii = list(plans.keys())
    lengths = [plans[radius].total_length for radius in radii]

    plt.figure(figsize=(8, 5))
    plt.plot(radii, lengths, "o-", linewidth=2, markersize=7)
    for radius, length in zip(radii, lengths):
        plt.text(radius, length, f"{length:.1f}", fontsize=9, ha="left", va="bottom")
    plt.title("Lungimea totala in functie de raza minima")
    plt.xlabel("Raza minima")
    plt.ylabel("Lungimea totala")
    plt.grid(True, alpha=0.35)
    plt.tight_layout()
    plt.savefig(file_path, dpi=160)
    plt.close()
    return file_path
