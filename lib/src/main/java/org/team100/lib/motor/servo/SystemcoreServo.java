package org.team100.lib.motor.servo;

import org.wpilib.hardware.discrete.PWM;

public class SystemcoreServo implements Servo {
    private static final int MAX_US = 2400;
    private static final int MIN_US = 600;

    private final PWM m_servo;

    public SystemcoreServo(int channel) {
        m_servo = new PWM(channel);
    }

    @Override
    public void set(double value) {
        int pulseWidth_us = (int) (MIN_US + value * (MAX_US - MIN_US));
        m_servo.setPulseTimeMicroseconds(pulseWidth_us);
    }

    @Override
    public double get() {
        int pulseWidth_us = m_servo.getPulseTimeMicroseconds();
        return (double) (pulseWidth_us - MIN_US) / (MAX_US - MIN_US);
    }

    @Override
    public void close() {
        m_servo.close();
    }
}
