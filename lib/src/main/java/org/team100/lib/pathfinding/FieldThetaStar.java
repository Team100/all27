package org.team100.lib.pathfinding;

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

}
