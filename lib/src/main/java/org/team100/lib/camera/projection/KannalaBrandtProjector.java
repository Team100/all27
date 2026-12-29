package org.team100.lib.camera.projection;

import gtsam.Cal3Fisheye;
import gtsam.Key;
import gtsam.PinholeCamera;
import gtsam.PinholeCameraCal3Fisheye;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Pose3;
import gtsam.Values;

public class KannalaBrandtProjector implements Projector {
    private final PinholeCamera<Cal3Fisheye> m_camera;

    public KannalaBrandtProjector(Values result, Key poseKey, Key calKey) {
        Cal3Fisheye resultCal = result.atCal3Fisheye(calKey);
        Pose3 resultPose = result.atPose3(poseKey);
        m_camera = PinholeCameraCal3Fisheye.newPinholeCameraCal3Fisheye(resultPose, resultCal);
    }

    @Override
    public Point2 project(Point3 landmark) {
        return m_camera.project(landmark);
    }
}
