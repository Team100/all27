package org.team100.lib.pathfinding.commands;

import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.pathfinding.ThetaStarTrajectory;
import org.team100.lib.trajectory.se2.TrajectorySE2;
import org.team100.lib.visualization.TrajectoryVisualization;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;

/**
 * The command puts the trajectory up on glass.
 * 
 * The function is for use with DriveWithTrajectoryFunction
 */
public class TrajectoryPreview extends Command implements Function<Pose2d, TrajectorySE2> {
    Supplier<Pose2d> m_start;
    TrajectoryVisualization m_viz;
    ThetaStarTrajectory m_tf;

    public TrajectoryPreview(LoggerFactory fieldLogger, ThetaStarTrajectory tf, Supplier<Pose2d> start) {
        m_start = start;
        m_viz = new TrajectoryVisualization(fieldLogger, "autonavigate");
        m_tf = tf;
    }

    /** Provide the trajectory to the driver */
    @Override
    public TrajectorySE2 apply(Pose2d p) {
        return m_tf.apply(p);
    }

    @Override
    public void execute() {
        TrajectorySE2 traj = m_tf.apply(m_start.get());
        m_viz.setViz(traj);
    }

    @Override
    public void end(boolean interrupted) {
        m_viz.clear();
    }

}
