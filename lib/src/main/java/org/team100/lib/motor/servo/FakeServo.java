package org.team100.lib.motor.servo;

/** Just returns whatever you set */
public class FakeServo implements Servo {
    private double value;

    @Override
    public void set(double value) {
        this.value = value;
    }

    @Override
    public double get() {
        return value;
    }

    @Override
    public void close() {
    }

}
