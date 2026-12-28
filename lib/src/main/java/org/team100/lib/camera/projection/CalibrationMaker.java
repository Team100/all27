package org.team100.lib.camera.projection;

import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.CalibrationLogger;

import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Values;

public interface CalibrationMaker<T extends Calibration<T>> {

    String name();
    
    T defaultPrior();

    Projector projector(Values result, Key poseKey, Key calKey);

    void addProjectionFactor(
            NonlinearFactorGraph graph,
            Key poseKey,
            Key calKey,
            Point3 landmark,
            Point2 measured);

    T getResult(Key key, NonlinearFactorGraph graph, Values result);

    CalibrationLogger<T> logger(LoggerFactory loggerFactory);
}
