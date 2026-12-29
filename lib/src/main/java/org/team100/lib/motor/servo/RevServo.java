package org.team100.lib.motor.servo;

import com.revrobotics.servohub.ServoChannel;
import com.revrobotics.servohub.ServoChannel.ChannelId;
import com.revrobotics.servohub.ServoHub;

public class RevServo implements Servo {
    private static final int MAX_US = 2400;
    private static final int MIN_US = 600;

    private final ServoHub m_hub;
    private final ServoChannel m_servo;

    public RevServo(ServoHub hub, int channel) {
        m_hub = hub;
        m_servo = hub.getServoChannel(ChannelId.fromInt(channel));
    }

    /**
     * @param value [0,1]
     */
    @Override
    public void set(double value) {
        int pulseWidth_us = (int) (MIN_US + value * (MAX_US - MIN_US));
        m_servo.setPulseWidth(pulseWidth_us);
    }

    @Override
    public double get() {
        int pulseWidth_us = m_servo.getPulseWidth().get();
        return (double) (pulseWidth_us - MIN_US) / (MAX_US - MIN_US);
    }

    @Override
    public void close() {
        m_hub.close();
    }
}
