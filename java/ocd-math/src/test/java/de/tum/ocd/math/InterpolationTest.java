package de.tum.ocd.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

class InterpolationTest {
    private static final double[] XP = {0.0, 1.0, 3.0};
    private static final double[] FP = {10.0, 20.0, 0.0};

    @Test
    void clampsOutsideSupport() {
        assertEquals(10.0, Interpolation.interp(-5.0, XP, FP));
        assertEquals(0.0, Interpolation.interp(7.0, XP, FP));
    }

    @Test
    void interpolatesLinearlyBetweenPoints() {
        assertEquals(15.0, Interpolation.interp(0.5, XP, FP), 1e-15);
        assertEquals(10.0, Interpolation.interp(2.0, XP, FP), 1e-15);
    }

    @Test
    void returnsSupportPoints() {
        assertEquals(10.0, Interpolation.interp(0.0, XP, FP), 1e-15);
        assertEquals(20.0, Interpolation.interp(1.0, XP, FP), 1e-15);
        assertEquals(0.0, Interpolation.interp(3.0, XP, FP), 1e-15);
    }

    @Test
    void rejectsMismatchedLengths() {
        assertThrows(
                IllegalArgumentException.class,
                () -> Interpolation.interp(0.5, XP, new double[] {1.0, 2.0}));
    }
}
