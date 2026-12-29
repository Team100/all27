package org.team100.lib.pathfinding;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;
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

}
