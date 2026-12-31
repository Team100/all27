package org.team100.lib.subsystems.se2.commands.helper;

import org.team100.lib.geometry.Metrics;
import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.BooleanLogger;
import org.team100.lib.logging.LoggerFactory.ControlSE2Logger;
import org.team100.lib.logging.LoggerFactory.DoubleLogger;
import org.team100.lib.logging.LoggerFactory.StateSE2Logger;
import org.team100.lib.reference.se2.ReferenceSE2;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.state.StateSE2;
import org.team100.lib.subsystems.se2.SubsystemSE2;

public abstract class ReferenceControllerSE2 {
    private final SubsystemSE2 m_subsystem;
    final ReferenceSE2 m_reference;
    private final StateSE2Logger m_log_measurement;
    private final StateSE2Logger m_log_current;
    private final ControlSE2Logger m_log_next;
    private final StateSE2Logger m_log_error;
    private final DoubleLogger m_logToGo;
    private final BooleanLogger m_logDone;

    public ReferenceControllerSE2(
            LoggerFactory parent,
            SubsystemSE2 subsystem,
            ReferenceSE2 reference) {
        LoggerFactory log = parent.type(this);
        m_subsystem = subsystem;
        m_reference = reference;
        m_log_measurement = log.StateSE2Logger(Level.TRACE, "measurement");
        m_log_current = log.StateSE2Logger(Level.TRACE, "current");
        m_log_next = log.controlSE2Logger(Level.TRACE, "next");
        m_log_error = log.StateSE2Logger(Level.TRACE, "error");
        m_logToGo = log.doubleLogger(Level.TRACE, "to go");
        m_logDone = log.booleanLogger(Level.TRACE, "done");
    }

    /**
     * Distance between the measurement and the goal.
     * 
     * Use this to start, or finish, parallel commands while this one is still
     * running, e.g. "start doing X if Y is near the goal."
     * 
     * This actually uses the max of the "reference" idea of
     * "togo" and the "measurement" idea of "togo", to accommodate
     * wrapping.
     */
    public double toGo() {
        double refToGo = m_reference.toGo();
        StateSE2 measurement = m_subsystem.getState();
        StateSE2 goal = m_reference.goal();
        if (goal == null)
            return 0;
        double measurementToGo = Metrics.l2Norm(goal.minus(measurement));
        return Math.max(refToGo, measurementToGo);
    }

    void log() {
        StateSE2 measurement = m_subsystem.getState();
        StateSE2 current = m_reference.current();
        ControlSE2 next = m_reference.next();
        StateSE2 error = current.minus(measurement);
        m_log_measurement.log(() -> measurement);
        m_log_current.log(() -> current);
        m_log_next.log(() -> next);
        m_log_error.log(() -> error);
        m_logToGo.log(() -> toGo());
        m_logDone.log(() -> isDone());
    }

    /**
     * Trajectory is complete, and measurement or controller error is within
     * tolerance.
     * 
     * Use this with "until()" to end the command.
     */
    public abstract boolean isDone();
}
