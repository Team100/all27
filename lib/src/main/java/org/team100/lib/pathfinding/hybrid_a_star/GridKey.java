package org.team100.lib.pathfinding.hybrid_a_star;

import java.util.Objects;

// Discretized Key for Closed Set / HashMap lookups
class GridKey {
    /**
     * Cell size for position (meters)
     * 
     * The position cell size has a large effect on runtime.
     */
    private static final double POS_RES = 0.5;
    /**
     * Cell size for velocity (m/s)
     * 
     * The velocity cell size doesn't seem to matter very much.
     */
    private static final double VEL_RES = 0.5;

    final int ix, iy, ivx, ivy;

    GridKey(State s) {
        this.ix = (int) Math.floor(s.x / POS_RES);
        this.iy = (int) Math.floor(s.y / POS_RES);
        this.ivx = (int) Math.round(s.vx / VEL_RES);
        this.ivy = (int) Math.round(s.vy / VEL_RES);
    }

    @Override
    public boolean equals(Object o) {
        if (this == o)
            return true;
        if (!(o instanceof GridKey k))
            return false;
        return ix == k.ix && iy == k.iy && ivx == k.ivx && ivy == k.ivy;
    }

    @Override
    public int hashCode() {
        return Objects.hash(ix, iy, ivx, ivy);
    }
}