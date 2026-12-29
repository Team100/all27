package org.team100.lib.camera.projection;

import org.team100.lib.logging.Level;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.LoggerFactory.CalibrationLogger;
import org.team100.lib.uncertainty.VariableR1;

import gtsam.Cal3DS2;
import gtsam.GenericProjectionFactor2Cal3DS2;
import gtsam.Key;
import gtsam.Marginals;
import gtsam.Matrix3;
import gtsam.NonlinearFactorGraph;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Values;
import gtsam.Vector;
import gtsam.Vector4;
import gtsam.shared_ptr;

public class BrownConradyMaker implements CalibrationMaker<BrownConrady> {
    /**
     * The prior should be a pretty good guess.
     */
    private static final BrownConrady DEFAULT_PRIOR = new BrownConrady(
            VariableR1.fromStdDev(1000, 200),
            VariableR1.fromStdDev(1000, 200),
            VariableR1.fromStdDev(0.0, 0.001),
            VariableR1.fromStdDev(500, 100),
            VariableR1.fromStdDev(500, 100),
            VariableR1.fromStdDev(0, 0.2),
            VariableR1.fromStdDev(0, 0.2),
            VariableR1.fromStdDev(0, 0.2),
            VariableR1.fromStdDev(0, 0.2));

    @Override
    public String name() {
        return "Brown-Conrady";
    }

    @Override
    public BrownConrady defaultPrior() {
        return DEFAULT_PRIOR;
    }

    @Override
    public Projector projector(Values result, Key poseKey, Key calKey) {
        return new BrownConradyProjector(result, poseKey, calKey);
    }

    /** Add a GenericProjectionFactor2 of appropriate type */
    @Override
    public void addProjectionFactor(
            NonlinearFactorGraph graph,
            Key poseKey,
            Key calKey,
            Point3 landmark,
            Point2 measured) {
        shared_ptr<GenericProjectionFactor2Cal3DS2> f = //
                GenericProjectionFactor2Cal3DS2.newGenericProjectionFactor2Cal3DS2(
                        poseKey, calKey, landmark, measured, PX_NOISE, false);
        graph.add(f);
    }

    /** Extract the calibration, with sigma, from the result. */
    @Override
    public BrownConrady getResult(Key key, NonlinearFactorGraph graph, Values result) {
        Cal3DS2 mean = result.atCal3DS2(key);
        Marginals marginals = Marginals.QR(graph, result);
        Vector sigmaV = marginals.marginalCovariance(key).diagonal_cwiseSqrt();
        Matrix3 K = mean.K();
        Vector4 k = mean.k();
        // NOTE, this forces skew to be zero, because it's always zero in reality
        return new BrownConrady(
                VariableR1.fromStdDev(K.at(0, 0), sigmaV.at(0)),
                VariableR1.fromStdDev(K.at(1, 1), sigmaV.at(1)),
                VariableR1.fromStdDev(0.0, sigmaV.at(2)),
                VariableR1.fromStdDev(K.at(0, 2), sigmaV.at(3)),
                VariableR1.fromStdDev(K.at(1, 2), sigmaV.at(4)),
                VariableR1.fromStdDev(k.at(0), sigmaV.at(5)),
                VariableR1.fromStdDev(k.at(1), sigmaV.at(6)),
                VariableR1.fromStdDev(k.at(2), sigmaV.at(7)),
                VariableR1.fromStdDev(k.at(3), sigmaV.at(8)));
    }

    @Override
    public CalibrationLogger<BrownConrady> logger(LoggerFactory loggerFactory, String name) {
        return loggerFactory.brownConradyLogger(Level.COMP, name);
    }

    @Override
    public BrownConrady fuse(BrownConrady a, BrownConrady b) {
        return new BrownConrady(
                m_kFusor.fuse(a.fx(), b.fx()),
                m_kFusor.fuse(a.fy(), b.fy()),
                m_kFusor.fuse(a.s(), b.s()),
                m_kFusor.fuse(a.u0(), b.u0()),
                m_kFusor.fuse(a.v0(), b.v0()),
                m_dFusor.fuse(a.k1(), b.k1()),
                m_dFusor.fuse(a.k2(), b.k2()),
                m_dFusor.fuse(a.p1(), b.p1()),
                m_dFusor.fuse(a.p2(), b.p2()));
    }
}
