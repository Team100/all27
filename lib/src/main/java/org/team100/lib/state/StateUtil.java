package org.team100.lib.state;

import org.team100.lib.trajectory.se2.TimedControlSE2;

public class StateUtil {
    private static final boolean DEBUG = false;

    /**
     * Linear interpolation by time.
     * 
     * Velocity of this state is the initial velocity.
     * Acceleration of this state is constant through the whole arc.
     */
    public static TimedControlSE2 interpolate(TimedControlSE2 a, TimedControlSE2 b, double delta_t) {

        if (delta_t < 0)
            throw new IllegalArgumentException("delta_t must be non-negative");
        if (DEBUG)
            System.out.println("lerp");
        double tLerp = a.t() + delta_t;

        double s = delta_t / (b.t() - a.t());
        if (DEBUG)
            System.out.printf("t0 %f t1 %f delta t %f s %f\n",
                    a.t(), b.t(), delta_t, s);

        ControlSE2 clerp = new ControlSE2(
                a.c().x().interpolate(b.c().x(), s),
                a.c().y().interpolate(b.c().y(), s),
                a.c().theta().interpolate(b.c().theta(), s));

        if (DEBUG)
            System.out.printf("tlerp %f\n", tLerp);

        return new TimedControlSE2(tLerp, clerp);

    }
}
