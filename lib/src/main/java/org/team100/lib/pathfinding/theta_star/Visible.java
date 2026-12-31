package org.team100.lib.pathfinding.theta_star;

/**
 * Check the line-of-sight between two points in the grid.
 * 
 * TODO: change this to accumulate the cost of cells visited.
 */
public interface Visible {
    /** True if (x0, y0) can see (x1, y1) */
    boolean visible(Grid g, int x0, int y0, int x1, int y1);
}
