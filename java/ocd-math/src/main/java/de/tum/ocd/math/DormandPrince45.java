package de.tum.ocd.math;

/**
 * Fixed step Dormand-Prince 4(5) integrator, the Java counterpart of
 * {@code tam::helpers::numerical::integration_step_DoPri45}.
 *
 * <p>All stage buffers are allocated once in the constructor; {@link #step} performs no allocation
 * and evaluates the stages in the same order and with the same coefficient grouping as the C++
 * implementation so that both produce identical results up to libm differences.
 */
public final class DormandPrince45 {
    private final int n;
    private final double[] k1;
    private final double[] k2;
    private final double[] k3;
    private final double[] k4;
    private final double[] k5;
    private final double[] k6;
    private final double[] stage;

    public DormandPrince45(int stateVectorLength) {
        this.n = stateVectorLength;
        this.k1 = new double[n];
        this.k2 = new double[n];
        this.k3 = new double[n];
        this.k4 = new double[n];
        this.k5 = new double[n];
        this.k6 = new double[n];
        this.stage = new double[n];
    }

    /**
     * Advances {@code x} in place by one step of size {@code h}.
     *
     * @param system right hand side
     * @param t current time
     * @param x state vector, updated in place
     * @param h step size
     */
    public void step(OdeSystem system, double t, double[] x, double h) {
        system.evaluate(t, x, k1);

        for (int i = 0; i < n; i++) {
            stage[i] = x[i] + h * (1.0 / 5 * k1[i]);
        }
        system.evaluate(t + 1.0 / 5 * h, stage, k2);

        for (int i = 0; i < n; i++) {
            stage[i] = x[i] + h * (3.0 / 40 * k1[i] + 9.0 / 40 * k2[i]);
        }
        system.evaluate(t + 3.0 / 10 * h, stage, k3);

        for (int i = 0; i < n; i++) {
            stage[i] = x[i] + h * (44.0 / 45 * k1[i] - 56.0 / 15 * k2[i] + 32.0 / 9 * k3[i]);
        }
        system.evaluate(t + 4.0 / 5 * h, stage, k4);

        for (int i = 0; i < n; i++) {
            stage[i] =
                    x[i]
                            + h
                                    * (19372.0 / 6561 * k1[i]
                                            - 25360.0 / 2187 * k2[i]
                                            + 64448.0 / 6561 * k3[i]
                                            - 212.0 / 729 * k4[i]);
        }
        system.evaluate(t + 8.0 / 9 * h, stage, k5);

        for (int i = 0; i < n; i++) {
            stage[i] =
                    x[i]
                            + h
                                    * (9017.0 / 3168 * k1[i]
                                            - 355.0 / 33 * k2[i]
                                            + 46732.0 / 5247 * k3[i]
                                            + 49.0 / 176 * k4[i]
                                            - 5103.0 / 18656 * k5[i]);
        }
        system.evaluate(t + h, stage, k6);

        for (int i = 0; i < n; i++) {
            double v5 =
                    35.0 / 384 * k1[i]
                            + 500.0 / 1113 * k3[i]
                            + 125.0 / 192 * k4[i]
                            - 2187.0 / 6784 * k5[i]
                            + 11.0 / 84 * k6[i];
            x[i] = x[i] + v5 * h;
        }
    }
}
