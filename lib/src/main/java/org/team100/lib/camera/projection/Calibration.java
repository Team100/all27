package org.team100.lib.camera.projection;

import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.Values;

public interface Calibration<T extends Calibration<T>> {
    void addPrior(Key key, NonlinearFactorGraph graph, Values values);

    T scaleNoise(double a);
}
