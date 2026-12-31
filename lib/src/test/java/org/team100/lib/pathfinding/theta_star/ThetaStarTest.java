package org.team100.lib.pathfinding.theta_star;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;
import org.team100.lib.geometry.se2.DirectionSE2;
import org.team100.lib.geometry.se2_universal_cover.WindingPose2d;
import org.team100.lib.geometry.se2_universal_cover.WindingWaypointSE2;
import org.team100.lib.path.se2.PathSE2;
import org.team100.lib.path.se2.PathSE2Factory;
import org.team100.lib.pathfinding.Grid2026;
import org.team100.lib.spline.se2.SplineSE2;
import org.team100.lib.spline.se2.SplineSE2Factory;
import org.team100.lib.trajectory.se2.TrajectorySE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Factory;
import org.team100.lib.trajectory.se2.TrajectorySE2ToVectorSeries;
import org.team100.lib.trajectory.se2.constraint.ConstantConstraint;
import org.team100.lib.trajectory.se2.constraint.TimingConstraint;
import org.team100.lib.util.ChartUtil;
import org.wpilib.math.geometry.Translation2d;

public class ThetaStarTest {
    @Test
    void test0() {
        int[][] grid = {
                { 0, 0, 0, 0, 0 },
                { 0, 0, 0, 0, 0 },
                { 0, 1, 1, 1, 0 },
                { 0, 0, 0, 0, 0 },
                { 0, 0, 0, 0, 0 }
        };
        ThetaStar th = new ThetaStar(new Grid(grid), new Bresenham());
        List<Point> path = th.search(1, 1, 3, 4);
        System.out.println(path);
        Draw.draw(th.grid, path);
    }

    @Test
    void test1() {
        int[][] grid = {
                { 0, 0, 0, 0, 0 },
                { 0, 0, 0, 0, 0 },
                { 0, 1, 1, 1, 0 },
                { 0, 0, 0, 0, 0 },
                { 0, 0, 0, 0, 0 }
        };
        ThetaStar th = new ThetaStar(new Grid(grid), new DDA());
        List<Point> path = th.search(1, 1, 3, 4);
        System.out.println(path);
        Draw.draw(th.grid, path);
    }

    @Test
    void testPerformance() {
        // int xmax = 160;
        // int ymax = 80;
        int xmax = 80;
        int ymax = 40;
        int[][] grid = new int[ymax][xmax];
        ThetaStar th = new ThetaStar(new Grid(grid), new DDA());
        List<Point> path = new ArrayList<>();
        int N = 1000;
        long t0 = System.nanoTime();
        for (int i = 0; i < N; ++i) {
            // ET is proportional to area.
            // On my machine: 1.5 ms for 160x80, 0.4 ms for 80x40
            path = th.search(0, 0, xmax - 1, ymax - 1);
        }
        long t1 = System.nanoTime();
        System.out.printf("ET (sec) %f\n", (t1 - t0) / (1e9 * N));
        System.out.println(path);
        Draw.draw(th.grid, path);
    }

    @Test
    void test2026() {
        Grid2026 grid2026 = new Grid2026();
        Grid grid = new Grid(grid2026.grid);
        ThetaStar th = new ThetaStar(grid, new DDA());
        FieldThetaStar fts = new FieldThetaStar(th, Grid2026.SCALE);
        List<Point> path = fts.search(new Translation2d(2, 3.5), new Translation2d(14, 4.5));
        Draw.draw(grid, path);
    }

    @Test
    void testPath() {
        Grid2026 grid2026 = new Grid2026();
        Grid grid = new Grid(grid2026.grid);
        ThetaStar th = new ThetaStar(grid, new DDA());
        FieldThetaStar fts = new FieldThetaStar(th, Grid2026.SCALE);
        List<Translation2d> path = fts.fieldSearch(new Translation2d(2, 3.5), new Translation2d(14, 4.5));

        List<WindingWaypointSE2> waypoints = new ArrayList<>();
        for (int i = 0; i < path.size(); ++i) {
            Translation2d t1 = path.get(i);
            WindingPose2d p = new WindingPose2d(t1, 0);
            DirectionSE2 course;
            if (i == 0) {
                // use the first segment
                Translation2d t2 = path.get(i + 1);
                course = DirectionSE2.irrotational(t2.minus(t1).getAngle().get());
            } else if (i == path.size() - 1) {
                // use the last segment
                Translation2d t0 = path.get(i - 1);
                course = DirectionSE2.irrotational(t1.minus(t0).getAngle().get());
            } else {
                // use the secant
                Translation2d t0 = path.get(i - 1);
                Translation2d t2 = path.get(i + 1);
                course = DirectionSE2.irrotational(t2.minus(t0).getAngle().get());
            }

            waypoints.add(new WindingWaypointSE2(p, course, 1.2));
        }

        List<SplineSE2> splines = SplineSE2Factory.splinesFromWaypoints(waypoints);

        PathSE2Factory pathFactory = new PathSE2Factory();
        PathSE2 pathSE2 = pathFactory.get(splines);

        List<TimingConstraint> constraints = List.of(new ConstantConstraint(3, 6));
        TrajectorySE2Factory tFactory = new TrajectorySE2Factory(constraints);

        TrajectorySE2 traj = tFactory.fromPath(pathSE2, 0, 0);
        System.out.println(traj);

        ChartUtil.plotOverlay(new TrajectorySE2ToVectorSeries(0.1).convert(traj), 500);

    }

}
