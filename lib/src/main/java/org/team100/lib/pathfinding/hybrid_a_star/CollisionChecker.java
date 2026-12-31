package org.team100.lib.pathfinding.hybrid_a_star;

/** Simple obstacle interface */
public interface CollisionChecker {
    boolean isCollisionFree(double x, double y);
}