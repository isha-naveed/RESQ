"""Make docs/floorplan_preview.png and docs/offline_coverage.png (algorithm sanity check)."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

from .floorplan import BASE, DANGER, RUBBLE, WALL, load
from .offline_sim import run

BG = "#0B1B31"


def floorplan_png(plan, path):
    fig, ax = plt.subplots(figsize=(10, 6.2), dpi=160)
    fig.patch.set_facecolor(BG)
    ax.set_facecolor(BG)
    cmap = ListedColormap(["#16355C", "#8CA3C4", "#B7793B", "#A31D1D", "#14866F"])
    ax.imshow(plan.classes, origin="lower", cmap=cmap, vmin=0, vmax=4,
              extent=[0, plan.width_m, 0, plan.height_m])
    for v in plan.victims:
        ax.scatter(v["x"], v["y"], s=170, c="#EF4444", edgecolors="white", linewidths=1.6, zorder=5)
        ax.text(v["x"], v["y"], str(v["id"]), color="white", ha="center", va="center", fontsize=8, fontweight="bold", zorder=6)
    sp = plan.spawn_points(3)
    for (x, y), n, c in zip(sp, ("T", "S", "A"), ("#FF6B2C", "#14B8A6", "#38BDF8")):
        ax.scatter(x, y, s=150, c=c, edgecolors="white", linewidths=1.6, zorder=5)
        ax.text(x, y, n, color="white", ha="center", va="center", fontsize=8, fontweight="bold", zorder=6)
    ax.annotate("0.5 m gap\n(SERPENT / AERO only)", xy=(13.25, 9.75), xytext=(16.6, 11.0), color="#7DD3FC", fontsize=8,
                arrowprops=dict(arrowstyle="->", color="#7DD3FC"), ha="center")
    ax.text(16.5, 9.0, "Room C\ncollapsed door", color="#FFD9A8", fontsize=7.5, ha="center", va="center")
    ax.text(5.5, 2.0, "deployment base", color="#BFF5E8", fontsize=7.5, ha="center")
    ax.text(10.0, 3.8, "danger zone", color="#FFB4B4", fontsize=7.5, ha="center")
    ax.set_xticks(range(0, 21, 2)); ax.set_yticks(range(0, 13, 2))
    ax.tick_params(colors="#9FB4D3", labelsize=7)
    for s in ax.spines.values():
        s.set_color("#24477A")
    ax.set_title("RESQ floor plan v0  (20 m x 12 m, 4 victims)", color="white", fontsize=11, loc="left")
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in ("#8CA3C4", "#B7793B", "#A31D1D", "#14866F")]
    ax.legend(handles, ["wall", "rubble", "danger zone", "base"], loc="upper center", bbox_to_anchor=(0.5, -0.06),
              ncol=4, frameon=False, labelcolor="#C9D6EA", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, facecolor=BG)
    plt.close(fig)


def coverage_png(plan, path):
    fig, ax = plt.subplots(figsize=(9, 4.8), dpi=160)
    fig.patch.set_facecolor(BG)
    ax.set_facecolor("#0F2038")
    cols = {"TERRA": "#FF6B2C", "TERRA+SERPENT": "#14B8A6", "TERRA+SERPENT+AERO": "#38BDF8"}
    for names in (["TERRA"], ["TERRA", "SERPENT"], ["TERRA", "SERPENT", "AERO"]):
        r = run(plan, names, t_max=600)
        t, c = zip(*r["curve"])
        label = "+".join(names)
        ax.plot(t, np.array(c) * 100, lw=2.4, color=cols[label], label=label)
        t90 = next((x for x, y in r["curve"] if y >= 0.9), None)
        print(label, "t90=", t90, "final=%.2f" % r["coverage"], "victims found at", {k: round(v["t"]) for k, v in sorted(r["found"].items())})
    ax.set_xlabel("simulated time (s)", color="#C9D6EA"); ax.set_ylabel("explored free area (%)", color="#C9D6EA")
    ax.set_ylim(0, 102); ax.grid(color="#24477A", alpha=.5)
    ax.tick_params(colors="#9FB4D3")
    for s in ax.spines.values():
        s.set_color("#24477A")
    ax.legend(frameon=False, labelcolor="white")
    ax.set_title("Offline sanity-sim (no physics) - NOT evaluation data", color="white", fontsize=10, loc="left")
    fig.tight_layout()
    fig.savefig(path, facecolor=BG)
    plt.close(fig)


if __name__ == "__main__":
    p = load("floorplans/resq_v0.txt")
    floorplan_png(p, "docs/floorplan_preview.png")
    coverage_png(p, "docs/offline_coverage.png")
