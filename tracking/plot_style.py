"""Shared look of all the figures. The rules are in docs/DESIGN.md."""

from __future__ import annotations

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

SILLAR, PAPER, BASALT, ASH, HAIR = "#EDEFEA", "#F6F7F3", "#1B2230", "#59616B", "#C9CDC5"
INDIGO, OCHRE, TEAL, FAULT = "#2F4FB5", "#C77700", "#0C8F86", "#B3261E"
INDIGO_SOFT, OCHRE_SOFT, GROUND = "#D5DCF0", "#F0DFC2", "#DDE0D8"

_fonts = {f.name for f in font_manager.fontManager.ttflist}
FONT = next((f for f in ("Bahnschrift", "DIN Alternate", "DejaVu Sans") if f in _fonts), "sans-serif")

plt.rcParams.update({
    "font.family": [f for f in (FONT, "Segoe UI", "DejaVu Sans") if f in _fonts],  # Bahnschrift has no minus sign
    "font.size": 11.5, "text.color": BASALT,
    "figure.facecolor": PAPER, "axes.facecolor": PAPER, "savefig.facecolor": PAPER, "figure.dpi": 150, "savefig.dpi": 150,
    "axes.edgecolor": HAIR, "axes.linewidth": 1.0, "axes.labelcolor": ASH, "axes.labelsize": 11,
    "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False,
    "axes.grid": True, "axes.grid.axis": "y", "grid.color": "#DFE2DB", "grid.linewidth": 0.8, "axes.axisbelow": True,
    "xtick.color": ASH, "ytick.color": ASH, "xtick.labelsize": 10.5, "ytick.labelsize": 10.5,
    "xtick.major.size": 4, "ytick.major.size": 0,
    "lines.linewidth": 2.0, "lines.solid_capstyle": "round", "legend.frameon": False, "legend.fontsize": 10.5,
})


def heading(fig, title: str, subtitle: str = "", x: float = 0.045, y: float = 0.965) -> None:
    """Figure title at the top left, with one line below it."""
    fig.text(x, y, title, fontsize=20, color=BASALT, va="top")
    if subtitle:
        fig.text(x, y - 0.40 / fig.get_figheight(), subtitle, fontsize=12, color=ASH, va="top")


def panel(ax, title: str, note: str = "") -> None:
    """Panel title at the left, over the plot, with an optional note below it."""
    ax.annotate(title, (0, 1), (0, 24 if note else 9), xycoords="axes fraction", textcoords="offset points", fontsize=13.5, color=BASALT)
    if note:
        ax.annotate(note, (0, 1), (0, 8), xycoords="axes fraction", textcoords="offset points", fontsize=10.5, color=ASH)


def limit(ax, value: float, text: str, side: str = "right", above: bool = True) -> None:
    ax.axhline(value, color=ASH, lw=1.3, ls=(0, (5, 3.5)), zorder=1.5)
    ax.annotate(text, (1 if side == "right" else 0, value), (-4 if side == "right" else 4, 4 if above else -4), xycoords=("axes fraction", "data"),
                textcoords="offset points", ha=side, va="bottom" if above else "top", fontsize=10, color=ASH)


def name_line(ax, x: float, y: float, text: str, color: str, dx: float = 8, dy: float = 0, ha: str = "left") -> None:
    """Name of a line next to it: a coloured dot on the line and the text in ink."""
    ax.plot([x], [y], "o", ms=6.5, color=color, mec=PAPER, mew=1.6, zorder=6)
    ax.annotate(text, (x, y), (dx, dy), textcoords="offset points", ha=ha, va="center", fontsize=10.5, color=BASALT, zorder=6)


def hours(ax, lo: float = 6, hi: float = 18, step: int = 2) -> None:
    ax.set_xlim(lo - 0.5, hi + 0.5)
    ticks = np.arange(lo, hi + 1, step)
    ax.set_xticks(ticks, [f"{int(h):02d}:00" for h in ticks])


def degrees(ax, lo: float = -60, hi: float = 60, step: int = 30) -> None:
    ax.set_ylim(lo * 1.08, hi * 1.08)
    ticks = np.arange(lo, hi + 1, step)
    ax.set_yticks(ticks, [f"{int(v)}°".replace("-", "−") for v in ticks])


def hillside(ax, theta_deg: float, sun_deg: float, slope_deg: float, shade: float, width: float = 2.28, pitch: float = 5.70, hub: float = 1.5) -> None:
    """Section across the rows at real proportions. sun_deg: sun angle from the vertical, East negative."""
    tan = np.tan(np.radians(slope_deg))
    gx = np.array([-9.0, 9.0]); gz = -gx * tan - hub
    ax.fill_between(gx, gz - 6, gz, color=GROUND, lw=0, zorder=1.5)
    ax.plot(gx, gz, color=BASALT, lw=1.4, zorder=1.6)
    for x in np.arange(-9, 9, 0.33):
        z = -x * tan - hub
        ax.plot([x, x - 0.26], [z, z - 0.3], color=ASH, lw=0.6, zorder=1.6)
    th, s = np.radians(theta_deg), np.radians(sun_deg)
    along, sun = np.array([np.cos(th), -np.sin(th)]), np.array([np.sin(s), np.cos(s)])
    centres = [np.array([k * pitch, -k * pitch * tan]) for k in (-1, 0, 1)]
    # Light that passes over the edge of the neighbour on the side of the sun
    source = centres[0] if sun[0] < 0 else centres[2]
    edge = max((source - along * width / 2, source + along * width / 2), key=lambda p: p @ np.array([-sun[1], sun[0]]) * np.sign(sun[0]))
    for off in np.linspace(0, 2.2, 6):
        p = edge + off * np.array([-sun[1], sun[0]]) * np.sign(sun[0])
        ax.plot([p[0] + 4 * sun[0], p[0] - 22 * sun[0]], [p[1] + 4 * sun[1], p[1] - 22 * sun[1]], color=OCHRE, lw=1.6 if off == 0 else 0.7,
                alpha=1 if off == 0 else 0.55, zorder=1)
    for c in centres:
        ax.plot([c[0], c[0]], [c[1] - hub, c[1]], color=BASALT, lw=2.2, zorder=2)
        a, b = c - along * width / 2, c + along * width / 2
        ax.plot([a[0], b[0]], [a[1], b[1]], color=INDIGO, lw=5.5, solid_capstyle="butt", zorder=3)
    if shade > 1e-4:  # the shaded part is the end nearest to the ground, on the side away from the light
        low = min((centres[1] - along * width / 2, centres[1] + along * width / 2), key=lambda p: p @ np.array([-sun[1], sun[0]]) * np.sign(sun[0]))
        end = low + (centres[1] - low) * 2 * shade
        ax.plot([low[0], end[0]], [low[1], end[1]], color=BASALT, lw=5.5, solid_capstyle="butt", zorder=4)
    for c in centres:
        ax.plot(*c, "o", ms=5, color=PAPER, mec=BASALT, mew=1.3, zorder=5)
    ax.set_xlim(-7.4, 7.4); ax.set_ylim(-3.6, 3.2); ax.set_aspect("equal"); ax.axis("off")
    for x, name, side in ((0.01, "East", "left"), (0.99, "West", "right")):
        ax.annotate(name, (x, 0.025), xycoords="axes fraction", color=ASH, fontsize=10.5, ha=side, zorder=7)
