package org.team100.lib.pathfinding.hybrid_a_star;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.function.Supplier;

import org.team100.lib.pathfinding.Grid2026;
import org.team100.lib.state.ControlR1;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.trajectory.se2.ControlSE2Series;
import org.team100.lib.trajectory.se2.TimedControlSE2;
import org.team100.lib.trajectory.se2.TrajectorySE2Actuation;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public class HybridAStarTrajectory
        implements Function<Pose2d, TrajectorySE2Actuation> {

    Supplier<Translation2d> m_end;
    HybridAStar m_planner;

    public HybridAStarTrajectory(Supplier<Translation2d> end) {
        m_end = end;
        Grid2026 grid2026 = new Grid2026();
        m_planner = new HybridAStar(grid2026);
    }

    @Override
    public TrajectorySE2Actuation apply(Pose2d p) {
        Translation2d start = p.getTranslation();
        Translation2d end = m_end.get();
        State s0 = new State(0, start.getX(), start.getY(), 0, 0);
        State s1 = new State(0, end.getX(), end.getY(), 0, 0);
        List<TimedControlR2> controls = m_planner.findPath(s0, s1);

        List<TimedControlSE2> se2List = toSe2(controls);
        return new ControlSE2Series(se2List);
    }

    /** Project R2 control into SE2 by leaving theta alone */
    private List<TimedControlSE2> toSe2(List<TimedControlR2> controls) {
        List<TimedControlSE2> se2List = new ArrayList<>();
        for (TimedControlR2 c : controls) {
            ControlSE2 cse2 = new ControlSE2(
                    c.control().x(),
                    c.control().y(),
                    new ControlR1());
            se2List.add(new TimedControlSE2(c.time(), cse2));
        }
        return se2List;
    }
}
