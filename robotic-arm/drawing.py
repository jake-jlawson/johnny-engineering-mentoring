"""
Draws the arm (side view, like the whiteboard sketch) on a matplotlib axis.
You shouldn't need to change this file to experiment with control.
"""

import math

from matplotlib.patches import Circle, Rectangle


class ArmScene:
    def __init__(self, ax, arm, target, colours=("dimgray",), labels=None):
        self.ax = ax
        self.arm = arm
        size = arm.length * 1.15

        ax.set_xlim(-size, size)
        ax.set_ylim(-arm.post_height - 0.1, size)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])

        # Ground, post and a dashed horizontal line through the pivot (theta = 0)
        ax.axhline(-arm.post_height, color="black", linewidth=3)
        ax.add_patch(Rectangle((-0.04, -arm.post_height), 0.08, arm.post_height, color="gray"))
        ax.plot([-size, size], [0, 0], "k--", linewidth=0.8, alpha=0.5)

        # Where we want the arm to be
        ax.plot([0, arm.length * math.cos(target)], [0, arm.length * math.sin(target)],
                "--", color="green", linewidth=2, label=f"target ({math.degrees(target):.0f}°)")

        # One thick line per arm (so we can overlay several controllers)
        self.arm_lines = []
        self.tip_dots = []
        for i, colour in enumerate(colours):
            label = labels[i] if labels else None
            (line,) = ax.plot([], [], color=colour, linewidth=10, solid_capstyle="butt",
                              alpha=0.85, label=label)
            (tip,) = ax.plot([], [], "o", color="crimson", markersize=6)
            self.arm_lines.append(line)
            self.tip_dots.append(tip)

        # The motor at the pivot
        ax.add_patch(Circle((0, 0), 0.05, color="darkorange", zorder=5))
        ax.legend(loc="upper left", fontsize=8)

    def update(self, angles):
        """Redraw each arm at the given angles (radians)."""
        for line, tip, angle in zip(self.arm_lines, self.tip_dots, angles):
            x = self.arm.length * math.cos(angle)
            y = self.arm.length * math.sin(angle)
            line.set_data([0, x], [0, y])
            tip.set_data([x], [y])
