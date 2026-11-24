"""Draw a scale plan from the site profile and the checked USD collider bounds."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def draw(site, geometry, destination):
    fig, ax = plt.subplots(figsize=(13, 9), constrained_layout=True)
    fig.patch.set_facecolor("#f4f7f8")
    ax.set_facecolor("#f4f7f8")
    xmin, xmax, ymin, ymax = site["interior_bounds_xy_m"]
    ax.add_patch(Rectangle((xmin, ymin), xmax-xmin, ymax-ymin, fc="#fffefa", ec="#405060", lw=1.2))
    zone_style = {
        "receiving": ("#af630c", (-13.48, -7.16), "RECEIVING"),
        "electrical": ("#5c6e31", (-5.1, 10.47), "ELECTRICAL"),
        "water": ("#125b63", (.16, -.37), "WATER TREATMENT"),
        "air": ("#325181", (11.33, 7.62), "AIR SYSTEMS"),
    }
    for key, zone in site["zones"].items():
        x0, x1, y0, y1 = zone["bounds"]
        color, _, _ = zone_style[key]
        ax.add_patch(Rectangle((x0, y0), x1-x0, y1-y0, fc=color, alpha=.09, ec="none"))
    for item in geometry["colliders"]:
        lo, hi = item["box"]
        group = item["path"].split("/")[2]
        if group == "Stations":
            continue
        color = {"Water": "#277c84", "Air": "#5078a6", "Electrical": "#788447",
                 "Receiving": "#a87947", "Dock": "#947e5d"}.get(group, "#657886")
        ax.add_patch(Rectangle(lo[:2], hi[0]-lo[0], hi[1]-lo[1], fc=color, ec="#314453", lw=.5))
    waypoints = site["world_waypoints"]
    for route, color in (("primary", "#ae6009"), ("bypass", "#147a9d")):
        path = site["routes"][route]
        ax.plot(*zip(*(waypoints[p] for p in path)), color=color, lw=2.2,
                linestyle="-" if route == "primary" else "--", alpha=.91, zorder=3)
    for s in site["stations"]:
        pose = s["nominal_stop_world"]
        x, y = pose["x"], pose["y"]
        color = zone_style[s["zone"]][0]
        fitted = s["status"] == "equipped"
        width, height = s["footprint_size_m"]
        ax.add_patch(Rectangle((x-width/2, y-height/2), width, height,
                               fc="#f3fcff" if fitted else "#fffefa", ec=color, lw=1.25,
                               linestyle="-" if fitted else "--", zorder=5))
        ax.text(x, y, s["id"], ha="center", va="center", fontsize=8.8, color=color,
                fontweight="bold" if fitted else "normal", zorder=6)
        face = s["world_face_center_m"]
        dx, dy = s["camera"]["world_look_direction"][:2]
        _, panel_width, _ = s["panel_size_m"]
        wx, wy = -.5*panel_width*dy, .5*panel_width*dx
        ax.plot((face[0]-wx, face[0]+wx), (face[1]-wy, face[1]+wy), color=color, lw=1.4, zorder=4)
        ax.annotate("", xy=face[:2], xytext=(x+.64*dx, y+.64*dy),
                    arrowprops={"arrowstyle": "->", "lw": .85, "color": color}, zorder=4)
    block = site["future_blockage"]["world_bounds_m"]
    a, b = block
    ax.add_patch(Rectangle(a[:2], b[0]-a[0], b[1]-a[1], fc="none", ec="#a34435", lw=1.25, hatch="///"))
    ax.text(5.68, 4.6, "Future blockage", va="center", fontsize=8.4, color="#963c2a")
    for color, loc, label in zone_style.values():
        ax.text(*loc, label, color=color, weight="bold", fontsize=10, ha="center", va="center", zorder=6,
                bbox={"facecolor": "#fffefa", "edgecolor": "none", "alpha": .94, "pad": 2.5})
    ax.text(-12, -8.57, "Go2 dock", va="top", ha="center", fontsize=8.5, color="#263641")
    jambs = sorted((item["box"] for item in geometry["colliders"] if "/Portal_" in item["path"]),
                   key=lambda box: box[0][0])
    portal_width = jambs[1][0][0] - jambs[0][1][0]
    ax.text(-6.5, 5.58, f"{portal_width:.2f} m portal", ha="center", va="top", fontsize=8, color="#495b2c")
    ax.annotate("", (xmax, ymax+.7), (xmin, ymax+.7), arrowprops={"arrowstyle":"<->","color":"#405060"})
    ax.text(0, ymax+.88, "34 m", ha="center", va="bottom", color="#405060", weight="bold")
    ax.annotate("", (xmin-.9, ymax), (xmin-.9, ymin), arrowprops={"arrowstyle":"<->","color":"#405060"})
    ax.text(xmin-1.05, 0, "22 m", ha="right", va="center", rotation=90, color="#405060", weight="bold")
    ax.set_xlim(-19, 18.5)
    ax.set_ylim(-11.85, 12.35)
    ax.set_aspect("equal")
    ax.set_xlabel("World X (m)  •  East →", color="#405060")
    ax.set_ylabel("World Y (m)  •  North →", color="#405060")
    for spine in ax.spines.values():
        spine.set_visible(False)
    fig.suptitle("Factory V2  /  34 × 22 m production hall", fontsize=18, color="#203241", fontweight="bold")
    handles = [
        Line2D([], [], color="#ae6009", lw=2.2, label="Primary route"),
        Line2D([], [], color="#147a9d", lw=2.2, linestyle="--", label="Bypass"),
        Rectangle((0, 0), 1, 1, fc="#f3fcff", ec="#405060", label="Equipped stop"),
        Rectangle((0, 0), 1, 1, fc="#fffefa", ec="#405060", ls="--", label="Planned stop"),
    ]
    ax.legend(handles=handles, frameon=False, loc="upper center", bbox_to_anchor=(.5, -.12), ncol=4)
    fig.savefig(destination, dpi=150)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", type=Path)
    parser.add_argument("geometry", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    draw(load(args.profile), load(args.geometry), args.destination)
