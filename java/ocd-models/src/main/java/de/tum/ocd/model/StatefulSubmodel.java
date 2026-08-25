package de.tum.ocd.model;

/**
 * A submodel that contributes states to the composed vehicle model.
 *
 * <p>This is the runtime-composition replacement for the C++ {@code concept}s: instead of
 * concatenating the state vectors at compile time via templates, the composed model asks every
 * submodel for its length and hands it a slice of the shared state array.
 */
public interface StatefulSubmodel {
    /** Number of states this submodel contributes (constant for a given instance). */
    int stateVectorLength();

    /** Reads this submodel's states out of the composed state vector starting at {@code offset}. */
    void readStateVector(double[] x, int offset);

    /** Writes this submodel's derivatives into the composed derivative vector at {@code offset}. */
    void writeDerivative(double[] xDot, int offset);

    /** Evaluates the submodel equations for the currently set state and inputs. */
    void evaluate();
}
