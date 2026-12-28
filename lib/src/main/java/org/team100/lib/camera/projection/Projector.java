package org.team100.lib.camera.projection;

import gtsam.Point2;
import gtsam.Point3;

public interface Projector {
    Point2 project(Point3 landmark);
}
