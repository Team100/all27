package org.team100.lib.visualization;

import java.util.List;
import java.util.function.Supplier;

import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.StructArrayLogger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.trajectory.DrivetrainSplineSample;
import org.wpilib.math.trajectory.Trajectory;

public class TrajectoryVisualization {
    private final StructArrayLogger<Pose2d> m_log_trajectory;

    public TrajectoryVisualization(LoggerFactory fieldLogger, String name) {
        m_log_trajectory = fieldLogger.structArrayLogger(Level.TRACE, name, Pose2d.struct);
    }

    public void setViz(Supplier<List<Pose2d>> poses) {
        if (poses == null)
            return;
        List<Pose2d> poseList = poses.get();
        m_log_trajectory.log(() -> poseList.toArray(Pose2d[]::new));
    }

    public void setViz(Trajectory<DrivetrainSplineSample> m_trajectory) {
        m_log_trajectory.log(() -> m_trajectory.getSamples().stream().map(p -> p.pose).toArray(Pose2d[]::new));
    }

    public void setViz(List<Pose2d> poses) {
        m_log_trajectory.log(() -> poses.toArray(Pose2d[]::new));
    }

    public void clear() {
        m_log_trajectory.log(() -> new Pose2d[] {});
    }

}
