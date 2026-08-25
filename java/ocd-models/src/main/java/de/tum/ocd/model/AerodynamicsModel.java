package de.tum.ocd.model;

import de.tum.ocd.types.AeroModelInput;
import de.tum.ocd.types.AeroModelOutput;

/** Stateless aerodynamics model, counterpart of {@code AerodynamicsModelBase}. */
public interface AerodynamicsModel {
    /** Evaluates the aerodynamics model, writing the result into the caller-owned {@code output}. */
    void evaluate(AeroModelInput input, AeroModelOutput output);
}
