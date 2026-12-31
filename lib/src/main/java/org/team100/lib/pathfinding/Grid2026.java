package org.team100.lib.pathfinding;

import java.util.List;

import org.team100.lib.geometry.GeometryUtil;
import org.team100.lib.pathfinding.hybrid_a_star.CollisionChecker;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;

/**
 * Grid with fixed obstacles in 2026, with 0.2 m grid and 0.4 m buffer.
 * All "open" cells have the same cost, i.e. "bump" and "trench" are the same.
 * TODO: add bump cost.
 * Depot is unmodeled.
 */
public class Grid2026 implements CollisionChecker {
    public static final double SCALE = 0.2;
    private static final double BUFFER = 0.4;
    // Actual sizes measured from Onshape.
    private static final Rectangle2d field = new Rectangle2d(
            new Translation2d(0, 0), new Translation2d(16.5, 8.1));
    private static final Rectangle2d hub1 = new Rectangle2d(
            new Translation2d(4.0, 3.4), new Translation2d(5.2, 4.6));
    private static final Rectangle2d hub2 = new Rectangle2d(
            new Translation2d(12.5, 3.4), new Translation2d(11.3, 4.6));
    private static final Rectangle2d trench1 = new Rectangle2d(
            new Translation2d(4.0, 1.3), new Translation2d(5.2, 1.6));
    private static final Rectangle2d trench2 = new Rectangle2d(
            new Translation2d(11.3, 1.3), new Translation2d(12.5, 1.6));
    private static final Rectangle2d trench3 = new Rectangle2d(
            new Translation2d(4.0, 6.5), new Translation2d(5.2, 6.8));
    private static final Rectangle2d trench4 = new Rectangle2d(
            new Translation2d(11.3, 6.5), new Translation2d(12.5, 6.8));
    private static final Rectangle2d tower1 = new Rectangle2d(
            new Translation2d(1.0, 3.3), new Translation2d(1.1, 3.3));
    private static final Rectangle2d tower2 = new Rectangle2d(
            new Translation2d(15.4, 3.9), new Translation2d(15.5, 3.9));
    private static final Rectangle2d tower3 = new Rectangle2d(
            new Translation2d(1.0, 4.1), new Translation2d(1.1, 4.1));
    private static final Rectangle2d tower4 = new Rectangle2d(
            new Translation2d(15.4, 4.7), new Translation2d(15.5, 4.7));

    private static final int ROWS = (int) Math.ceil(field.getYWidth() / SCALE);
    private static final int COLS = (int) Math.ceil(field.getXWidth() / SCALE);

    public final int[][] grid;
    // obstacle is outside, point must be inside
    private final List<Rectangle2d> m_inclusive;
    // obstacle is inside, point must be outside
    private final List<Rectangle2d> m_exclusive;

    public Grid2026() {
        System.out.printf("rows: %d cols %d\n", ROWS, COLS);
        grid = new int[ROWS][COLS];
        m_inclusive = List.of(
                GeometryUtil.offset(field, -1.0 * BUFFER));
        for (Rectangle2d r : m_inclusive) {
            fill(grid, SCALE, r, false);
        }
        m_exclusive = List.of(
                GeometryUtil.offset(hub1, BUFFER),
                GeometryUtil.offset(hub2, BUFFER),
                GeometryUtil.offset(trench1, BUFFER),
                GeometryUtil.offset(trench2, BUFFER),
                GeometryUtil.offset(trench3, BUFFER),
                GeometryUtil.offset(trench4, BUFFER),
                GeometryUtil.offset(tower1, BUFFER),
                GeometryUtil.offset(tower2, BUFFER),
                GeometryUtil.offset(tower3, BUFFER),
                GeometryUtil.offset(tower4, BUFFER));
        for (Rectangle2d r : m_exclusive) {
            fill(grid, SCALE, r, true);
        }
    }

    @Override
    public boolean isCollisionFree(double x, double y) {
        Translation2d p = new Translation2d(x, y);
        for (Rectangle2d r : m_inclusive) {
            if (!r.contains(p))
                return false;
        }
        for (Rectangle2d r : m_exclusive) {
            if (r.contains(p))
                return false;
        }
        return true;
    }

    private static void fill(int[][] grid, double scale, Rectangle2d r, boolean inside) {
        for (int row = 0; row < ROWS; ++row) {
            for (int col = 0; col < COLS; ++col) {
                double x = col * SCALE;
                double y = row * SCALE;
                if (inside) {
                    if (r.contains(new Translation2d(x, y))) {
                        // it's outside
                        grid[row][col] = 1;
                    }
                } else {
                    if (!r.contains(new Translation2d(x, y))) {
                        // it's outside
                        grid[row][col] = 1;
                    }
                }
            }
        }
    }
}
