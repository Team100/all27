package org.team100.lib.pathfinding.theta_star;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.geometry.se2.DirectionSE2;
import org.team100.lib.geometry.se2_universal_cover.WindingPose2d;
import org.team100.lib.geometry.se2_universal_cover.WindingWaypointSE2;
import org.team100.lib.path.se2.PathSE2;
import org.team100.lib.path.se2.PathSE2Factory;
import org.team100.lib.pathfinding.Grid2026;
import org.team100.lib.spline.se2.SplineSE2;
import org.team100.lib.spline.se2.SplineSE2Factory;
import org.team100.lib.trajectory.se2.TrajectorySE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;
import org.team100.lib.trajectory.se2.TrajectorySE2Factory;
import org.team100.lib.trajectory.se2.constraint.ConstantConstraint;
import org.team100.lib.trajectory.se2.constraint.TimingConstraint;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public class ThetaStarTrajectory implements Function<Pose2d, TrajectorySE2Actuation> {
    private static final boolean DEBUG = false;
    Supplier<Translation2d> m_end;
    FieldThetaStar m_planner;
    PathSE2Factory m_pathFactory;
    TrajectorySE2Factory m_trajFactory;

    public ThetaStarTrajectory(Supplier<Translation2d> end) {
        m_end = end;
        Grid2026 grid2026 = new Grid2026();
        Grid grid = new Grid(grid2026.grid);
        ThetaStar th = new ThetaStar(grid, new DDA());
        m_planner = new FieldThetaStar(th, Grid2026.SCALE);
        m_pathFactory = new PathSE2Factory();
        List<TimingConstraint> constraints = List.of(new ConstantConstraint(3, 6));
        m_trajFactory = new TrajectorySE2Factory(constraints);
    }

    @Override
    public TrajectorySE2 apply(Pose2d p) {
        Translation2d start = p.getTranslation();
        Translation2d end = m_end.get();
        List<Translation2d> path = m_planner.fieldSearch(start, end);
        if (DEBUG)
            System.out.println(path);
        List<WindingWaypointSE2> waypoints = waypoints(path);
        List<SplineSE2> splines = SplineSE2Factory.splinesFromWaypoints(waypoints);
        PathSE2 pathSE2 = m_pathFactory.get(splines);
        // TODO: non-zero start velocity
        TrajectorySE2 traj = m_trajFactory.fromPath(pathSE2, 0, 0);
        return traj;
    }

    /** This is the Catmul-Rom procedure for directions */
    private List<WindingWaypointSE2> waypoints(List<Translation2d> path) {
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
        return waypoints;
    }
}
