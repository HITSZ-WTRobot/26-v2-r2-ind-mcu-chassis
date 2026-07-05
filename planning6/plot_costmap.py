"""Costmap visualization diagnostics for planning6."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

from config import ENTRY_POINTS, RECT_OBSTACLES, TARGET_POINTS, ZONE2, ZONE3
from costmap import build_costmap


def plot_costmap(save_path: str = "costmap_debug.png"):
    cm = build_costmap()

    fig, axes = plt.subplots(1, 3, figsize=(22, 7))

    wx_edges = np.linspace(
        cm["x_min"],
        cm["x_min"] + cm["width"] * cm["resolution"],
        cm["width"] + 1,
    )
    wy_edges = np.linspace(
        cm["y_min"],
        cm["y_min"] + cm["height"] * cm["resolution"],
        cm["height"] + 1,
    )
    extent = [
        cm["x_min"],
        cm["x_min"] + cm["width"] * cm["resolution"],
        cm["y_min"],
        cm["y_min"] + cm["height"] * cm["resolution"],
    ]

    free = np.sum(cm["search_grid"] < 50)
    total = cm["width"] * cm["height"]

    ax = axes[0]
    obstacle_mask = cm["search_grid"] >= 50
    rgba = np.zeros((cm["height"], cm["width"], 4), dtype=np.float64)
    rgba[~obstacle_mask] = [0.85, 1.0, 0.85, 0.6]
    rgba[obstacle_mask] = [0.0, 0.0, 0.0, 1.0]
    ax.imshow(rgba, origin="lower", extent=extent, interpolation="nearest")
    ax.set_title(f"Search Grid: black=obstacle, green=free ({100*free/total:.0f}%)")
    _draw_field(ax)
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")

    ax = axes[1]
    im = ax.imshow(
        cm["dist_field"],
        origin="lower",
        extent=extent,
        cmap="RdYlGn_r",
        interpolation="nearest",
        vmin=0,
        vmax=max(1.0, np.max(cm["dist_field"])),
    )
    ax.set_title("Distance Field: red=near obstacle, green=clear")
    plt.colorbar(im, ax=ax, label="Clearance [m]", shrink=0.8)
    _draw_field(ax)

    ax = axes[2]
    ax.pcolormesh(
        wx_edges,
        wy_edges,
        obstacle_mask,
        cmap="Greys",
        vmin=0,
        vmax=1,
        edgecolors="none",
        alpha=0.9,
    )
    ax.set_title("Obstacle Map: black=obstacle, white=free")
    _draw_field(ax)
    ax.set_xlabel("X [m]")

    for ax_i in axes:
        ax_i.set_xlim(9.2, 12.2)
        ax_i.set_ylim(0.0, 6.2)
        ax_i.set_aspect("equal")
        ax_i.grid(True, alpha=0.2)

    plt.tight_layout()
    plt.savefig(save_path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"  costmap 诊断图已保存: {save_path}")
    print(f"  search_grid: {free}/{total} free ({100*free/total:.0f}%)")


def _draw_field(ax):
    ax.add_patch(
        Rectangle(
            (ZONE3.x_min, ZONE3.y_min),
            ZONE3.x_max - ZONE3.x_min,
            ZONE3.y_max - ZONE3.y_min,
            fill=False,
            edgecolor="cyan",
            linewidth=1.5,
            linestyle="--",
        )
    )
    ax.text((ZONE3.x_min + ZONE3.x_max) / 2, ZONE3.y_min - 0.12, "Z3", color="cyan", fontsize=10)
    ax.add_patch(
        Rectangle(
            (ZONE2.x_min, ZONE2.y_min),
            ZONE2.x_max - ZONE2.x_min,
            ZONE2.y_max - ZONE2.y_min,
            fill=False,
            edgecolor="red",
            linewidth=1.5,
            linestyle="--",
        )
    )
    ax.text((ZONE2.x_min + ZONE2.x_max) / 2, ZONE2.y_min - 0.12, "Z2 obs", color="red", fontsize=10)
    _draw_waypoints(ax)
    _draw_rect_obstacles(ax)


def _draw_waypoints(ax):
    for ep in ENTRY_POINTS:
        ax.plot(ep[0], ep[1], "go", markersize=8, markeredgecolor="black")
    for target in TARGET_POINTS:
        ax.plot(target[0], target[1], "m*", markersize=14, markeredgecolor="black")


def _draw_rect_obstacles(ax):
    for i, (x_min, x_max, y_min, y_max) in enumerate(RECT_OBSTACLES):
        ax.add_patch(
            Rectangle(
                (x_min, y_min),
                x_max - x_min,
                y_max - y_min,
                facecolor="red",
                alpha=0.35,
                edgecolor="darkred",
                linewidth=1.0,
                label="rect obstacle" if i == 0 else None,
            )
        )
