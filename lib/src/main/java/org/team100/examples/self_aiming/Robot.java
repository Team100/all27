package org.team100.examples.self_aiming;

import static org.team100.lib.util.TriggerUtil.whileTrue;

import org.team100.lib.coherence.Cache;
import org.team100.lib.coherence.Takt;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.framework.TimedRobot100;
import org.team100.lib.hid.DriverXboxControl;
import org.team100.lib.localization.simulation.ManualPose;
import org.team100.lib.logging.LogPoller;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.Logging;
import org.team100.lib.motor.ctre.CTREStartup;
import org.team100.lib.subsystems.r1.SelfAimingSubsystem;
import org.team100.lib.util.Startup;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Example Robot with a self-aiming mechanism.
 */
public class Robot extends TimedRobot100 {
    private final DriverXboxControl m_control;
    private final SelfAimingSubsystem m_subsystem;

    public Robot() {
        Startup.start();
        CTREStartup.start();
        LoggerFactory log = Logging.root();
        LoggerFactory fieldLogger = Logging.field();

        m_control = new DriverXboxControl(log, 0);

        // DRIVE

        // This is just for testing; in a real robot you'd use
        // the drivetrain here.
        ManualPose drive = new ManualPose(fieldLogger,
                MatchState::getAlliance,
                m_control::velocity,
                new Pose2d());

        // SUBSYSTEM

        Translation2d aimingPoint = new Translation2d(3, 4);
        m_subsystem = new SelfAimingSubsystem(
                aimingPoint,
                () -> drive.getState().pose());

        // BINDINGS

        // You could run the elevation command as the default, so that
        // it maintains the aiming point all the time.
        m_subsystem.setDefaultCommand(m_subsystem.holdAimingPoint());

        // Or you could run it only when you press a button.
        whileTrue(m_control::a,
                m_subsystem.holdAimingPoint());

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
