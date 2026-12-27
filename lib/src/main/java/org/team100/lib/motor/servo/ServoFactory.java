package org.team100.lib.motor.servo;

import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.servohub.ServoHub;

public class ServoFactory {
    private static final boolean REV = false;

    private static ServoHub hub;

    public static Servo get(int channel) {
        if (RobotBase.isSimulation())
            return new FakeServo();
        if (REV)
            return new RevServo(getHub(), channel);
        return new SystemcoreServo(channel);
    }

    private static ServoHub getHub() {
        if (hub == null)
            hub = new ServoHub(CANPort.CAN_S0, 0);
        return hub;
    }
}
