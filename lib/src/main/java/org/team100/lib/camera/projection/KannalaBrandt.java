package org.team100.lib.camera.projection;

import org.team100.lib.uncertainty.VariableR1;

import gtsam.Cal3Fisheye;
import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.PriorFactor;
import gtsam.Values;
import gtsam.Vector;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

/**
 * Complete camera calibration using 4 intrinsic parametres, skew, and 4
 * Kannala-Brandt distortion parameters, following the GTSAM Cal3Fisheye
 * calibration.
 */
public record KannalaBrandt(
        VariableR1 fx, VariableR1 fy, VariableR1 s,
        VariableR1 u0, VariableR1 v0,
        VariableR1 k1, VariableR1 k2, VariableR1 k3, VariableR1 k4) implements Calibration<KannalaBrandt> {

    @Override
    public void addPrior(Key key, NonlinearFactorGraph graph, Values values) {
        Cal3Fisheye calPrior = mean();
        shared_ptr<Diagonal> calN = sigma();
        shared_ptr<PriorFactor<Cal3Fisheye>> f = PriorFactor.PriorFactorCal3Fisheye(
                key, calPrior, calN);
        graph.add(f);
        values.insert(key, calPrior);

    }

    public KannalaBrandt scaleNoise(double a) {
        return new KannalaBrandt(
                fx.scaleNoise(a),
                fy.scaleNoise(a),
                s.scaleNoise(a),
                u0.scaleNoise(a),
                v0.scaleNoise(a),
                k1.scaleNoise(a),
                k2.scaleNoise(a),
                k3.scaleNoise(a),
                k4.scaleNoise(a));
    }

    private Cal3Fisheye mean() {
        return new Cal3Fisheye(
                fx().mean(),
                fy().mean(),
                s().mean(),
                u0().mean(),
                v0().mean(),
                k1().mean(),
                k2().mean(),
                k3().mean(),
                k4().mean());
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
                k3().sigma(),
                k4().sigma() }));
    }

    @Override
    public String toString() {
        return "KannalaBrandt [ "
                + "fx=" + fx
                + ", fy=" + fy
                + ", s=" + s
                + ", u0=" + u0
                + ", v0=" + v0
                + ", k1=" + k1
                + ", k2=" + k2
                + ", k3=" + k3
                + ", k4=" + k4
                + " ]";
    }
}
