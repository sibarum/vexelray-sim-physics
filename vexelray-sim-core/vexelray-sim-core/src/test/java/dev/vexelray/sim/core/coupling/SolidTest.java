package dev.vexelray.sim.core.coupling;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** A solid's inside and its surface's velocity, as a fluid reads them. */
class SolidTest {

    @Test
    void anAxisAlignedBoxContainsWhatIsWithinItsHalfExtents() {
        Solid s = Solid.resting(1, 2, 3, 0.5, 0.25, 0.1);
        assertTrue(s.contains(1.4, 2.2, 3.05));
        assertFalse(s.contains(1.6, 2, 3), "past the half extent along x");
        assertFalse(s.contains(1, 2.3, 3), "past it along y");
        assertEquals(8 * 0.5 * 0.25 * 0.1, s.volume(), 1e-15);
    }

    @Test
    void aTurnedBoxContainsWhatItsOwnFrameDoes() {
        // A quarter turn about z: the box's own x lies along the world's y.
        double h = Math.sqrt(0.5);
        Solid s = new Solid(0, 0, 0, 0, 0, h, h, 1, 0.1, 0.1, 0, 0, 0, 0, 0, 0);
        assertTrue(s.contains(0, 0.9, 0), "along the world's y, which is its long axis");
        assertFalse(s.contains(0.9, 0, 0), "along the world's x, which is its short one");
    }

    @Test
    void theSurfaceMovesWithTheCentreAndTheSpin() {
        // Spinning at 2 rad/s about z, moving at 1 m/s along x: a point 1 m above the centre moves at 1 − 2 along x.
        Solid s = new Solid(0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 2);
        assertEquals(-1, s.velocityX(0, 1, 0), 1e-12);
        assertEquals(0, s.velocityY(0, 1, 0), 1e-12);
        assertEquals(2, s.velocityY(1, 0, 0), 1e-12, "a point 1 m along x moves up at 2 m/s");
    }
}
