package org.team100.lib.camera.projection;

import gtsam.Cal3DS2;
import gtsam.Key;
import gtsam.PinholeCamera;
import gtsam.PinholeCameraCal3DS2;
import gtsam.Point2;
import gtsam.Point3;
import gtsam.Pose3;
import gtsam.Values;

public class BrownConradyProjector implements Projector {
    private final PinholeCamera<Cal3DS2> m_camera;

    public BrownConradyProjector(Values result, Key poseKey, Key calKey) {
        Cal3DS2 resultCal = result.atCal3DS2(calKey);
        Pose3 resultPose = result.atPose3(poseKey);
        m_camera = PinholeCameraCal3DS2.newPinholeCameraCal3DS2(resultPose, resultCal);
    }

    @Override
    public Point2 project(Point3 landmark) {
        return m_camera.project(landmark);
    }
}
