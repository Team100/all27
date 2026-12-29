package org.team100.lib.camera.projection;

import org.team100.lib.fusion.CovarianceInflation;
import org.team100.lib.fusion.Fusor;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.CalibrationLogger;

import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Values;
import gtsam.shared_ptr;
import gtsam.noiseModel.Isotropic;

public interface CalibrationMaker<T extends Calibration<T>> {

    static final shared_ptr<Isotropic> PX_NOISE = Isotropic.Sigma(2, 2.0);

    static final Fusor m_kFusor = new CovarianceInflation(0.01, 0.2);
    static final Fusor m_dFusor = new CovarianceInflation(0.01, 0.002);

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

    CalibrationLogger<T> logger(LoggerFactory loggerFactory, String name);

    T fuse(T a, T b);
}
