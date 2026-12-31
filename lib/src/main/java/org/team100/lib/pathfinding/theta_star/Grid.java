package org.team100.lib.pathfinding.theta_star;

public class Grid {

    /** Occupancy grid: 0 = free, 1 = full */
    public final int[][] grid;
    public final int rows;
    public final int cols;

    public Grid(int[][] grid) {
        this.grid = grid;
        this.rows = grid.length;
        this.cols = rows > 0 ? grid[0].length : 0;
    }

    /** Make a grid of new nodes matching this grid */
    public Node[][] nodes() {
        Node[][] nodes = new Node[rows][cols];
        for (int y = 0; y < rows; y++) {
            for (int x = 0; x < cols; x++) {
                nodes[y][x] = new Node(x, y);
            }
        }
        return nodes;
    }

    /** True if the cell is empty */
    public boolean open(int x, int y) {
        return x >= 0 && x < cols && y >= 0 && y < rows && grid[y][x] == 0;
    }

}
