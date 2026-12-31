package org.team100.lib.trajectory.se2;

import org.team100.lib.state.ControlSE2;

public record TimedControlSE2(double t, ControlSE2 c) {

}
