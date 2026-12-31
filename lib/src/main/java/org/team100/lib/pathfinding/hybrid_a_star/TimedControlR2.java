package org.team100.lib.pathfinding.hybrid_a_star;

import org.team100.lib.state.ControlR2;

public class TimedControlR2 {
    private final ControlR2 m_control;
    private final double m_time;

    public TimedControlR2(ControlR2 control, double time) {
        m_time = time;
        m_control = control;
    }

    public ControlR2 control() {
        return m_control;
    }

    public double time() {
        return m_time;
    }

}
