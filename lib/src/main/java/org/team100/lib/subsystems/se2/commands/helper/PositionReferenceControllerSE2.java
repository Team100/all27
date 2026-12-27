package org.team100.lib.subsystems.se2.commands.helper;

import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.reference.se2.ReferenceSE2;
import org.team100.lib.state.ControlSE2;
import org.team100.lib.subsystems.se2.PositionSubsystemSE2;

/**
 * Actuates a positional subsystem based on a positional reference.
 * 
 * Uses **outboard** positional control, so there's no controller here, it
 * just passes through the "next" reference.
 * 
 * The lifespan of this object is intended to be a single "playback" of a
 * trajectory, so create it in Command.initialize().
 */
public class PositionReferenceControllerSE2 extends ReferenceControllerSE2 {
    private final PositionSubsystemSE2 m_subsystem;
    private final double m_tolerance;

    /**
     * Call this from Command.initialize().
     */
    public PositionReferenceControllerSE2(
            LoggerFactory parent,
            PositionSubsystemSE2 subsystem,
            double tolerance,
            ReferenceSE2 reference) {
        super(parent, subsystem, reference);
        m_subsystem = subsystem;
        m_tolerance = tolerance;
        // initialize here so that the "done" state knows about the clock
        m_reference.initialize(subsystem.getState());
    }

    /**
     * This should be called in Command.execute().
     */
    public void execute() {
        try {
            ControlSE2 next = m_reference.next();
            m_subsystem.set(next);
            log();
        } catch (IllegalStateException ex) {
            // This happens when the trajectory generator produces an empty trajectory.
            System.out.println("PositionReferenceControllerSE2.execute() failed");
            ex.printStackTrace();
        }
    }

    public boolean isDone() {
        return m_reference.done() && toGo() < m_tolerance;
    }
}
