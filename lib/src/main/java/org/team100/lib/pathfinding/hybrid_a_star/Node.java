package org.team100.lib.pathfinding.hybrid_a_star;

// Search Node
class Node implements Comparable<Node> {
    final State state;
    final Node parent;
    final double gCost; // Time elapsed
    final double fCost; // gCost + heuristic
    // accel to get to this state
    final double ax;
    final double ay;

    Node(State state, Node parent, double gCost, double fCost, double ax, double ay) {
        this.state = state;
        this.parent = parent;
        this.gCost = gCost;
        this.fCost = fCost;
        this.ax = ax;
        this.ay = ay;
    }

    @Override
    public int compareTo(Node other) {
        return Double.compare(this.fCost, other.fCost);
    }

    @Override
    public String toString() {
        return "Node [" + state + "]";
    }
}