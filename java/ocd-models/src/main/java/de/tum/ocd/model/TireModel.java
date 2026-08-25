package de.tum.ocd.model;

import de.tum.ocd.types.TireModelInput;
import de.tum.ocd.types.TireModelOutput;

/** Stateless tire model, counterpart of {@code tam::ocd::interfaces::TireModelBase}. */
public interface TireModel {
    /** Evaluates the tire model, writing the result into the caller-owned {@code output}. */
    void evaluate(TireModelInput input, TireModelOutput output);
}
