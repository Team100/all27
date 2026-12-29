package org.team100.lib.localization.simulation;

import java.io.IOException;
import java.util.Arrays;
import java.util.function.DoubleSupplier;

import org.opencv.calib3d.Calib3d;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.MatOfPoint3f;
import org.opencv.core.Point;
import org.team100.lib.experiments.Experiment;
import org.team100.lib.experiments.Experiments;
import org.team100.lib.geometry.OpenCVUtil;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.util.StrUtil;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.vision.camera.OpenCvLoader;

/**
 * Project AprilTag corners into (u,v) camera coordinates, for testing.
 */
public class CornersFromPose {
    private static final boolean DEBUG = false;
    static {
        try {
            OpenCvLoader.forceLoad();
        } catch (IOException e) {
            throw new RuntimeException(e);
        }
    }

    // private final Random m_rand = new Random();
    private final DoubleSupplier m_noise;

    public CornersFromPose(DoubleSupplier noise) {
        m_noise = noise;
    }

    /**
     * Project the corners of the tag into the camera.
     * 
     * Returns four NORMALIZED UNDISTORTED camera pixel pairs, starting in lower
     * left, then counter-clockwise.
     */
    public double[] corners(Pose3d cameraPose, FieldTag100 tag) {
        Translation3d[] landmarks = tag.corners();
        if (DEBUG)
            System.out.printf("landmarks %s\n", Arrays.toString(landmarks));
        MatOfPoint3f objectPts = new MatOfPoint3f(
                OpenCVUtil.point(landmarks[0]),
                OpenCVUtil.point(landmarks[1]),
                OpenCVUtil.point(landmarks[2]),
                OpenCVUtil.point(landmarks[3]));
        // these are camera to world, i.e. inverse of camera pose.
        Transform3d cameraToWorld = new Transform3d(cameraPose, new Pose3d());

        if (DEBUG)
            System.out.printf("cTw %s\n", StrUtil.toStr(cameraToWorld));

        Mat rvec = OpenCVUtil.getRVec(cameraToWorld);
        Mat tvec = OpenCVUtil.getTVec(cameraToWorld);

        Mat kMat = getKMat();
        MatOfDouble dMat = getDMat();

        MatOfPoint2f out = new MatOfPoint2f();
        Calib3d.projectPoints(objectPts, rvec, tvec, kMat, dMat, out);
        Point[] pts = out.toArray();
        if (DEBUG)
            System.out.printf("pts %s\n", Arrays.toString(pts));
        // return null if any corner is out of view.
        // TODO: FOV parameters
        double fx = kMat.get(0, 0)[0];
        double fy = kMat.get(1, 1)[0];
        double cx = kMat.get(0, 2)[0];
        double cy = kMat.get(1, 2)[0];
        for (int i = 0; i < 4; ++i) {
            if (pts[i].x < cx - fx)
                return null;
            if (pts[i].y < cy - fy)
                return null;
            if (pts[i].x > cx + fx)
                return null;
            if (pts[i].y > cy + fy)
                return null;
        }
        // add a little bit of noise.
        return new double[] {
                pts[0].x + v(), pts[0].y + v(),
                pts[1].x + v(), pts[1].y + v(),
                pts[2].x + v(), pts[2].y + v(),
                pts[3].x + v(), pts[3].y + v()
        };
    }

    private MatOfDouble getDMat() {
        if (Experiments.INSTANCE.enabled(Experiment.OrbitCalibration)) {
            // distort input when running calibration.
            return new MatOfDouble(-0.2, -0.01, 0, 0);
        }
        return new MatOfDouble(0, 0, 0, 0);
    }

    private Mat getKMat() {
        if (Experiments.INSTANCE.enabled(Experiment.OrbitCalibration)) {
            Mat K = new Mat(3, 3, CvType.CV_32F);
            K.put(0, 0, //
                    800, 0, 900, //
                    0, 800, 500, //
                    0, 0, 1);
            return K;
        }
        return Mat.eye(3, 3, CvType.CV_32F);
    }

    /**
     * Pixel noise, representing the way the Apriltag detector fits corner points to
     * the image, which has some discretization noise at least.
     */
    private double v() {
        // std dev is one pixel.
        return m_noise.getAsDouble();
    }

}
