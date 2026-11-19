package dev.vexelray.sim.core.coupling;

/**
 * A solid as a fluid sees it, at one instant: an oriented box, where it is and how its surface moves. The half of the
 * boundary contract a body gives a fluid; {@link Load} is the half the fluid gives back.
 *
 * <h2>The contract</h2>
 *
 * In metres, seconds and radians, in the world's frame, {@code y} up: the frame both simulations share, whatever units
 * each works in inside. A coupled step runs over an interval: the body says where it is ({@code Solid}), the fluid runs
 * the interval with the solid held where it is and its surface moving at the velocity this gives
 * ({@link #velocityX} and the like), and says what it did to the solid ({@link Load}); then the body runs the same
 * interval with that load on it. Neither side imports the other: each meets this, and the coupling, which knows both,
 * passes one to the other.
 *
 * <p>Deeply immutable, so it may cross between lanes as a message.
 *
 * @param x  the centre, in metres; likewise {@code y} and {@code z}
 * @param qx the orientation, a unit quaternion taking the box's own frame to the world's; likewise {@code qy},
 *           {@code qz}, and {@code qw} its scalar part
 * @param hx the half extents along the box's own axes, in metres; likewise {@code hy} and {@code hz}
 * @param u  the centre's velocity, in metres a second; likewise {@code v} and {@code w}
 * @param ox the angular velocity, in radians a second, in the world's frame; likewise {@code oy} and {@code oz}
 */
public record Solid(double x, double y, double z, double qx, double qy, double qz, double qw, double hx, double hy,
                    double hz, double u, double v, double w, double ox, double oy, double oz) {

    /** A box at rest, axis-aligned, centred at {@code (x, y, z)} with half extents {@code (hx, hy, hz)}. */
    public static Solid resting(double x, double y, double z, double hx, double hy, double hz) {
        return new Solid(x, y, z, 0, 0, 0, 1, hx, hy, hz, 0, 0, 0, 0, 0, 0);
    }

    /** Whether the world point {@code (px, py, pz)} is inside the box, its surface included. */
    public boolean contains(double px, double py, double pz) {
        // The point's offset from the centre, turned into the box's own frame by the conjugate quaternion.
        double rx = px - x;
        double ry = py - y;
        double rz = pz - z;
        double[] local = rotate(-qx, -qy, -qz, qw, rx, ry, rz);
        return Math.abs(local[0]) <= hx && Math.abs(local[1]) <= hy && Math.abs(local[2]) <= hz;
    }

    /** The velocity along x of the solid's material at the world point {@code (px, py, pz)}: {@code u + (ω × r)ₓ}. */
    public double velocityX(double px, double py, double pz) {
        return u + oy * (pz - z) - oz * (py - y);
    }

    /** As {@link #velocityX}, along y. */
    public double velocityY(double px, double py, double pz) {
        return v + oz * (px - x) - ox * (pz - z);
    }

    /** As {@link #velocityX}, along z. */
    public double velocityZ(double px, double py, double pz) {
        return w + ox * (py - y) - oy * (px - x);
    }

    /** The box's volume, in cubic metres. */
    public double volume() {
        return 8 * hx * hy * hz;
    }

    /** {@code (rx, ry, rz)} turned by the unit quaternion {@code (ax, ay, az, aw)}. */
    static double[] rotate(double ax, double ay, double az, double aw, double rx, double ry, double rz) {
        // r + 2a × (a × r + aw r), a the vector part.
        double cx = ay * rz - az * ry + aw * rx;
        double cy = az * rx - ax * rz + aw * ry;
        double cz = ax * ry - ay * rx + aw * rz;
        return new double[] {rx + 2 * (ay * cz - az * cy), ry + 2 * (az * cx - ax * cz), rz + 2 * (ax * cy - ay * cx)};
    }
}
