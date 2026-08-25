package de.tum.ocd.math;

/**
 * Right hand side of an explicit ODE {@code x_dot = f(t, x)}.
 *
 * <p>The derivative is written into a caller-owned array so that neither the integrator nor the
 * model has to allocate during a simulation step.
 */
public interface OdeSystem {
    /** Number of states of the system. */
    int stateVectorLength();

    /**
     * Evaluates the right hand side.
     *
     * @param t current time
     * @param x state vector, must not be modified
     * @param xDot output buffer for the derivative, fully overwritten
     */
    void evaluate(double t, double[] x, double[] xDot);
}
