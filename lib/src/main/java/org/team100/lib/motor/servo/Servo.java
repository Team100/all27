package org.team100.lib.motor.servo;

public interface Servo {

    /** @param value [0,1] */
    void set(double value);

    /** @returns [0,1] */
    double get();

    void close();
}