package org.team100.lib.camera.projection;

import org.team100.lib.uncertainty.VariableR1;

import gtsam.Cal3DS2;
import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.PriorFactor;
import gtsam.Values;
import gtsam.Vector;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

/**
 * Complete camera calibration using 4 intrinsic parameters, skew, and 4
 * Brown-Conrady distortion parameters, following the GTSAM Cal3DS2 calibration.
 */
public record BrownConrady(
        VariableR1 fx, VariableR1 fy, VariableR1 s,
        VariableR1 u0, VariableR1 v0,
        VariableR1 k1, VariableR1 k2,
        VariableR1 p1, VariableR1 p2) implements Calibration<BrownConrady> {

    /** Add a prior factor to the graph, and add a prior value to the values. */
    @Override 
    public void addPrior(Key key, NonlinearFactorGraph graph, Values values) {
        Cal3DS2 calPrior = mean();
        shared_ptr<Diagonal> calN = sigma();
        shared_ptr<PriorFactor<Cal3DS2>> f = PriorFactor.PriorFactorCal3DS2(
                key, calPrior, calN);
        graph.add(f);
        values.insert(key, calPrior);
    }

    @Override 
    public BrownConrady scaleNoise(double a) {
        return new BrownConrady(
                fx.scaleNoise(a),
                fy.scaleNoise(a),
                s.scaleNoise(a),
                u0.scaleNoise(a),
                v0.scaleNoise(a),
                k1.scaleNoise(a),
                k2.scaleNoise(a),
                p1.scaleNoise(a),
                p2.scaleNoise(a));
    }

    private Cal3DS2 mean() {
        return new Cal3DS2(
                fx().mean(),
                fy().mean(),
                s().mean(),
                u0().mean(),
                v0().mean(),
                k1().mean(),
                k2().mean(),
                p1().mean(),
                p2().mean());
    }

    private shared_ptr<Diagonal> sigma() {
        return Diagonal.Sigmas(new Vector(new double[] {
                fx().sigma(),
                fy().sigma(),
                s().sigma(),
                u0().sigma(),
                v0().sigma(),
                k1().sigma(),
                k2().sigma(),
                p1().sigma(),
                p2().sigma() }));
    }

    @Override
    public String toString() {
        return "BrownConrady [ "
                + "fx=" + fx
                + ", fy=" + fy
                + ", s=" + s
                + ", u0=" + u0
                + ", v0=" + v0
                + ", k1=" + k1
                + ", k2=" + k2
                + ", p1=" + p1
                + ", p2=" + p2
                + " ]";
    }

}
