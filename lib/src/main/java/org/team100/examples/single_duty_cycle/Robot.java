package org.team100.examples.single_duty_cycle;

import static org.team100.lib.util.TriggerUtil.whileTrue;

import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.framework.TimedRobot100;
import org.team100.lib.hid.DriverXboxControl;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.Logging;
import org.team100.lib.logging.RobotLog;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.motor.ctre.CTREStartup;
import org.team100.lib.subsystems.r1.SingleDutyCycleSubsystem;
import org.team100.lib.util.Startup;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Example Robot with a single motor with duty-cycle control.
 * 
 * This is the simplest possible control, not usually useful for
 * anything "real."
 */
public class Robot extends TimedRobot100 {
    private final RobotLog m_robotLog;
    private final DriverXboxControl m_control;
    private final SingleDutyCycleSubsystem m_subsystem;

    public Robot() {
        Startup.start();
        CTREStartup.start();
        LoggerFactory log = Logging.root();
        m_robotLog = new RobotLog(log);
        TotalCurrentLog currentLog = m_robotLog.totalCurrentLog();

        // SUBSYSTEM

        m_subsystem = new SingleDutyCycleSubsystem(log, currentLog);

        // BINDINGS

        m_subsystem.setDefaultCommand(m_subsystem.stop());

        m_control = new DriverXboxControl(log, 0);

        whileTrue(m_control::a,
                m_subsystem.forward());
        whileTrue(m_control::b,
                m_subsystem.reverse());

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
        m_subsystem.close();
    }
}
