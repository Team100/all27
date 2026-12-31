package org.team100.lib.visualization;

import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;

/**
 * The command puts the trajectory up on glass.
 * 
 * The function is for use with DriveWithTrajectoryFunction
 */
public class TrajectoryPreview extends Command
        implements Function<Pose2d, TrajectorySE2Actuation> {
    Supplier<Pose2d> m_start;
    TrajectoryVisualization m_viz;
    Function<Pose2d, TrajectorySE2Actuation> m_tf;

    public TrajectoryPreview(
            LoggerFactory fieldLogger,
            Function<Pose2d, TrajectorySE2Actuation> tf,
            Supplier<Pose2d> start) {
        m_start = start;
        m_viz = new TrajectoryVisualization(fieldLogger, "autonavigate");
        m_tf = tf;
    }

    /** Provide the trajectory to the driver */
    @Override
    public TrajectorySE2Actuation apply(Pose2d p) {
        return m_tf.apply(p);
    }

    @Override
    public void execute() {
        TrajectorySE2Actuation traj = m_tf.apply(m_start.get());
        m_viz.setViz(traj::getPoses);
    }

    @Override
    public void end(boolean interrupted) {
        m_viz.clear();
    }

}
