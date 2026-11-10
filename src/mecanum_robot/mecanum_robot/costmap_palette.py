"""Shared RGB palette for Nav2 costmaps in RViz and the dashboard."""

from __future__ import annotations


def costmap_cost_rgb(value: int) -> tuple[int, int, int]:
    """Map a Nav2 cost byte to RViz's standard costmap color scheme.

    RViz maps costs 1..98 from blue through purple to red, reserves cyan for
    obstacle cost 99, and purple/magenta for lethal cost 100. The project
    visual-cloud renderer expands OccupancyGrid's 0..100 values to bytes, so
    convert back to the same 0..100 levels before applying that scheme.
    """
    cost = max(0, min(255, int(value)))
    level = round(cost * 100.0 / 255.0)
    if level <= 0:
        return (0, 0, 0)
    if level <= 98:
        red = (255 * level) // 100
        return (red, 0, 255 - red)
    if level == 99:
        return (0, 255, 255)
    return (255, 0, 255)
