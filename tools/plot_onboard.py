"""Plot every fixed evaluation window. Use only pressure residuals at capture time."""
from pathlib import Path
import argparse
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def plot(reference, candidate, out):
    """Retain all four trials and three windows on a common scale."""
    runs = ("7m", "12m", "14m", "serpentine")
    fig, axs = plt.subplots(len(runs), 3, figsize=(12, 8), sharex=True, sharey=True)
    fig.subplots_adjust(left=.1, right=.98, bottom=.1, top=.83, wspace=.09, hspace=.16)
    lines = []
    for i, name in enumerate(runs):
        for j, label in enumerate(["Start", "One third", "Two thirds"]):
            ax = axs[i,j]
            ax.set_facecolor("#f2f6f8")
            ax.grid(axis="y", color="#dbe3e9", linewidth=.6)
            ax.axhline(0., color="#75818e", lw=.8)
            for c, root in enumerate((reference, candidate)):
                x = np.loadtxt(root/name/str(j)/"pressure.csv", delimiter=",", skiprows=1)
                y = (x[:,1]-x[0,1])/9806.65
                line, = ax.plot(x[:,0], y, color=["#006778", "#bf4124"][c], linewidth=1.7)
                if i == j == 0:
                    lines.append(line)
            if i == 0:
                ax.set_title(label, fontsize=11, loc="left", pad=10)
            if j == 0:
                ax.set_ylabel(name, rotation=0, ha="right", va="center", labelpad=11)
            ax.spines[:].set_visible(False)
            ax.tick_params(length=0, pad=5, labelsize=9, colors="#3e5366")
            ax.set(xlim=(0,10), xticks=[0,2,4,6,8,10])
    fig.text(.022, .94, "BlueROV2   /   Relative depth error (m)", fontsize=19, weight="bold", color="#142f42")
    fig.text(.022, .9, "Simulated minus onboard pressure change, converted to depth. Positive means deeper.", fontsize=11)
    fig.legend(lines, ["Standard", "OpenFOAM"], frameon=False, loc="upper right",
               bbox_to_anchor=(.98,.977), ncol=2, fontsize=11)
    fig.text(.54, .045, "Time from window start (s)", ha="center")
    fig.savefig(out, dpi=155)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("reference", "candidate", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    plot(args.reference, args.candidate, args.out)
