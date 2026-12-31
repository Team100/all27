package org.team100.lib.pathfinding.theta_star;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.math.geometry.Translation2d;

/** A wrapper for theta-star that takes field coordinates */
public class FieldThetaStar {
    private final ThetaStar thetastar;
    private final double scale;

    public FieldThetaStar(ThetaStar thetastar, double scale) {
        this.thetastar = thetastar;
        this.scale = scale;
    }

    /**
     * Accepts endpoints in field coordinates.
     * Yields points in grid coordinates
     * TODO: change to field coordinate output
     */
    public List<Point> search(Translation2d start, Translation2d end) {
        return thetastar.search(
                (int) (start.getX() / scale),
                (int) (start.getY() / scale),
                (int) (end.getX() / scale),
                (int) (end.getY() / scale));
    }

    public List<Translation2d> fieldSearch(Translation2d start, Translation2d end) {
        List<Point> pointList = search(start, end);
        List<Translation2d> tList = new ArrayList<>();
        for (Point p : pointList) {
            Translation2d t = new Translation2d(p.x * scale, p.y * scale);
            tList.add(t);
        }
        return tList;
    }

}
