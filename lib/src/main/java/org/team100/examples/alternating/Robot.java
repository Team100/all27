package org.team100.examples.alternating;

import static org.team100.lib.util.TriggerUtil.whileTrue;
import static org.wpilib.command2.Commands.parallel;
import static org.wpilib.command2.Commands.sequence;

import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.config.CurrentLimit;
import org.team100.lib.config.Friction;
import org.team100.lib.config.PIDConstants;
import org.team100.lib.dynamics.r.RDynamics;
import org.team100.lib.dynamics.r.RDynamicsAnalytic;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.framework.TimedRobot100;
import org.team100.lib.hid.DriverXboxControl;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.Logging;
import org.team100.lib.logging.RobotLog;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.motor.MotorPhase;
import org.team100.lib.motor.NeutralMode100;
import org.team100.lib.motor.ctre.CTREStartup;
import org.team100.lib.profile.r1.TrapezoidProfileR1;
import org.team100.lib.reference.r1.ProfileReferenceR1;
import org.team100.lib.reference.r1.ReferenceR1;
import org.team100.lib.subsystems.r1.SingleAngularSubsystem;
import org.team100.lib.subsystems.r1.SingleDutyCycleSubsystem;
import org.team100.lib.util.CanId;
import org.team100.lib.util.Startup;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * An example robot with two subsystems: one angular, one open-loop.
 * 
 * For example, this could be an intake extension mechanism, and an intake
 * roller.
 * 
 * A typical actuation pattern with this sort of setup is to run the two
 * mechanisms alternately: run the first one until it's done, then run the
 * second one until it's done.
 */
public class Robot extends TimedRobot100 {
    private final RobotLog m_robotLog;
    private final DriverXboxControl m_control;
    private final SingleAngularSubsystem m_rotary;
    private final SingleDutyCycleSubsystem m_openloop;

    public Robot() {
        Startup.start();
        CTREStartup.start();
        LoggerFactory log = Logging.root();
        m_robotLog = new RobotLog(log);
        TotalCurrentLog currentLog = m_robotLog.totalCurrentLog();

        // CONFIGURATION

        CanId canId1 = new CanId(1);
        CANPort busId = CANPort.CAN_S0;
        NeutralMode100 neutral = NeutralMode100.COAST;
        MotorPhase phase1 = MotorPhase.FORWARD;
        CurrentLimit limit = new CurrentLimit(1, 1);
        double gearRatio = 6.0;
        double initialPosition = 0.0;
        Friction friction = new Friction(0.32, 0.32, 0.0, 0.5);
        PIDConstants pid = PIDConstants.makePositionPID(1);
        RDynamics dynamics = RDynamicsAnalytic.thinRod(0.1, 0.1);
        double xtolerance = 0.01;
        double vtolerance = 0.01;
        TrapezoidProfileR1 profile = new TrapezoidProfileR1(0.1, 0.25, xtolerance);
        ReferenceR1 ref = new ProfileReferenceR1(log, () -> profile, xtolerance, vtolerance);

        // SUBSYSTEMS

        m_rotary = new SingleAngularSubsystem(
                log, currentLog, canId1, busId, neutral, phase1, limit,
                friction, pid, gearRatio, initialPosition, dynamics, ref, xtolerance, vtolerance, true);

        m_openloop = new SingleDutyCycleSubsystem(log, currentLog);

        // BINDINGS

        m_rotary.setDefaultCommand(m_rotary.stop());
        m_openloop.setDefaultCommand(m_openloop.stop());

        m_control = new DriverXboxControl(log, 0);

        /**
         * Illustrates a short sequence: move, roll for 2 sec, move back.
         * 
         * Note the "hold position" command in the middle. Without this,
         * the rotary is uncontrolled during the 2 seconds.
         */
        whileTrue(m_control::rightTrigger,
                sequence(
                        m_rotary.position(1)
                                .until(m_rotary::atGoal),
                        parallel(
                                // hold postion during this period
                                m_rotary.position(1),
                                m_openloop.forward())
                                .withTimeout(2),
                        m_rotary.position(0)
                                .until(m_rotary::atGoal)));
    }

    @Override
    public void robotPeriodic() {
        Takt.update();
        Cache.refresh();
        CommandScheduler.getInstance().run();
        // Poll for logs after all the actuation is done
        LogPoller.log();
        if (Experiments.INSTANCE.enabled(Experiment.FlushOften)) {
            NetworkTableInstance.getDefault().flush();
        }
    }

    @Override
    public void teleopInit() {
    }

    @Override
    public void teleopPeriodic() {
    }

    @Override
    public void teleopExit() {
    }

    @Override
    public void close() {
        super.close();
        m_rotary.close();
        m_openloop.close();
    }
}
