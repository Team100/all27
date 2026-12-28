package org.team100.lib.camera;

import java.util.List;

import org.team100.lib.camera.projection.Calibration;
import org.team100.lib.camera.projection.CalibrationMaker;
import org.team100.lib.camera.projection.Projector;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.network.CameraReader;
import org.team100.lib.util.CDF;
import org.team100.lib.util.Stats;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

import gtsam.Key;
import gtsam.LevenbergMarquardtOptimizer;
import gtsam.LevenbergMarquardtParams;
import gtsam.NonlinearFactorGraph;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Pose3;
import gtsam.PriorFactor;
import gtsam.Rot3;
import gtsam.Values;
import gtsam.Vector;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

/**
 * Using GTSAM GenericProjectionFactor2 with (many) fixed tags, solve for camera
 * position and calibration. The position is irrelevant, it just allows the tags
 * to be placed arbitrarily. The goal is to obtain the calibration.
 * 
 * The tag target is described in CalibrationTarget.
 */
public class GtsamCalibrationSolver<T extends Calibration<T>> {
    /**
     * @param result calibration and its standard deviation
     * @param n      number of points used
     * @param rmse   root mean square error of reprojection
     * @param mae    mean absolute error of reprojection
     * @param p95    95th percentile of reprojection error
     */
    public record Result<T extends Calibration<T>>(
            T result, int n, double rmse, double mae, double p95) {
    }

    private static final boolean DEBUG = false;
    private static final Pose3d ORIGIN = new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.PI));
    // This pose prior needs to be a pretty good guess: in "front" of the tags
    // means negative x, and this rotation puts the z (bore) pointing at them.
    private static final Pose3 POSE_PRIOR = new Pose3(
            new Rot3(
                    0, 0, 1, //
                    -1, 0, 0, //
                    0, -1, 0), //
            new Point3(-1, 0, 0));
    private static final shared_ptr<Diagonal> POSE_PRIOR_NOISE = Diagonal.Sigmas(
            new Vector(new double[] { 1.5, 1.5, 1.5, 2.0, 2.0, 2.0 }));
    private static final Key CAL_KEY = Key.K(0);

    private final CalibrationMaker<T> m_maker;
    private final LevenbergMarquardtParams m_params;

    public GtsamCalibrationSolver(CalibrationMaker<T> maker) {
        m_maker = maker;
        m_params = new LevenbergMarquardtParams();
        m_params.setCeresDefaults();
        // this particular problem wants about 80 iterations, so the default, 50, is not
        // enough.
        m_params.setMaxIterations(200);
        // turn all the tolerances off to see what happens
        m_params.setRelativeErrorTol(0);
        m_params.setErrorTol(0);
        // watch the error
        // params.setVerbosity(Verbosity.ERROR);
    }

    public CalibrationMaker<T> maker() {
        return m_maker;
    }

    public Result<T> solve(
            T prior,
            List<CameraReader.Record<Blip>> records) {
        if (DEBUG)
            System.out.println("*** solve");

        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        Values values = new Values();

        prior.addPrior(CAL_KEY, graph, values);

        // number of factors (points) used.
        int n = 0;

        for (int recordIndex = 0; recordIndex < records.size(); ++recordIndex) {
            CameraReader.Record<Blip> frame = records.get(recordIndex);
            Key poseKey = Key.X(recordIndex);
            graph.add(PriorFactor.PriorFactorPose3(poseKey, POSE_PRIOR, POSE_PRIOR_NOISE));
            values.insert(poseKey, POSE_PRIOR);
            for (Blip blip : frame.values()) {
                int tagId = blip.getId();
                float[] corners = blip.getCorners();
                Translation3d[] landmarks = CalibrationTarget.landmarks(ORIGIN, tagId);
                for (int cornerIndex = 0; cornerIndex < 4; ++cornerIndex) {
                    Translation3d li = landmarks[cornerIndex];
                    Point3 landmark = new Point3(li.getX(), li.getY(), li.getZ());
                    Point2 measured = new Point2(corners[2 * cornerIndex], corners[2 * cornerIndex + 1]);
                    m_maker.addProjectionFactor(graph, poseKey, CAL_KEY, landmark, measured);
                    n++;
                }
            }
        }

        LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(
                graph, values, m_params);

        if (DEBUG) {
            System.out.printf("N: %d\n", n);
            System.out.println("*** optimize...");
        }
        Values result = optimizer.optimize();
        if (DEBUG) {
            System.out.println("*** ... done!");
            result.print("result");
        }

        // measure reprojection error
        CDF cdf = new CDF();
        Stats stats = new Stats();
        Stats rmsStats = new Stats();
        for (int recordIndex = 0; recordIndex < records.size(); ++recordIndex) {
            CameraReader.Record<Blip> frame = records.get(recordIndex);
            Key poseKey = Key.X(recordIndex);

            Projector projector = m_maker.projector(result, poseKey, CAL_KEY);

            for (Blip blip : frame.values()) {
                int tagId = blip.getId();
                Translation3d[] landmarks = CalibrationTarget.landmarks(ORIGIN, tagId);
                float[] corners = blip.getCorners();
                for (int cornerIndex = 0; cornerIndex < 4; ++cornerIndex) {
                    Translation3d li = landmarks[cornerIndex];
                    Point3 landmark = new Point3(li.getX(), li.getY(), li.getZ());
                    try {
                        Point2 estimate = projector.project(landmark);
                        Point2 measured = new Point2(corners[2 * cornerIndex], corners[2 * cornerIndex + 1]);
                        double error = measured.minus(estimate).norm();
                        cdf.add(error);
                        stats.update(error);
                        rmsStats.update(error * error);
                    } catch (RuntimeException e) {
                        if (DEBUG)
                            System.out.println("caught exception " + e);
                    }
                }
            }
        }

        // summary stats
        double rmse = n > 0 ? Math.sqrt(rmsStats.mean()) : 0;
        double mae = n > 0 ? stats.mean() : 0;
        double p95 = n > 0 ? cdf.inv().applyAsDouble(0.95) : 0;

        T result2 = m_maker.getResult(CAL_KEY, graph, result);

        return new Result<>(result2, n, rmse, mae, p95);
    }

}
