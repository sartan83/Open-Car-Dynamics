package de.tum.ocd.math;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

class DormandPrince45Test {
    /** The analytical solution of x' = -2x is x0 * exp(-2t). */
    @Test
    void integratesExponentialDecay() {
        OdeSystem system =
                new OdeSystem() {
                    @Override
                    public int stateVectorLength() {
                        return 1;
                    }

                    @Override
                    public void evaluate(double t, double[] x, double[] xDot) {
                        xDot[0] = -2.0 * x[0];
                    }
                };

        DormandPrince45 integrator = new DormandPrince45(1);
        double[] x = {1.0};
        double h = 0.001;
        for (int i = 0; i < 1000; i++) {
            integrator.step(system, i * h, x, h);
        }

        assertEquals(Math.exp(-2.0), x[0], 1e-12);
    }

    /** A linear right hand side has to be integrated exactly by a 5th order method. */
    @Test
    void integratesConstantDerivativeExactly() {
        OdeSystem system =
                new OdeSystem() {
                    @Override
                    public int stateVectorLength() {
                        return 2;
                    }

                    @Override
                    public void evaluate(double t, double[] x, double[] xDot) {
                        xDot[0] = 3.0;
                        xDot[1] = t;
                    }
                };

        DormandPrince45 integrator = new DormandPrince45(2);
        double[] x = {0.0, 0.0};
        integrator.step(system, 0.0, x, 0.5);

        assertEquals(1.5, x[0], 1e-15);
        assertEquals(0.125, x[1], 1e-15);
    }
}
