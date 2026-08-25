package de.tum.ocd.model.tire;

import de.tum.ocd.model.TireModel;
import de.tum.ocd.types.TireModelInput;
import de.tum.ocd.types.TireModelOutput;

/** Counterpart of {@code tam::ocd::tire_models::Linear}. */
public final class LinearTireModel implements TireModel {
    /** Parameters of the linear tire model. */
    public static final class Parameters {
        public double cSx = 3000.0;
        public double cAlpha = -0.1;
    }

    private final Parameters p = new Parameters();

    public Parameters parameters() {
        return p;
    }

    @Override
    public void evaluate(TireModelInput input, TireModelOutput output) {
        output.lateralForceN = p.cAlpha * input.slipAngleRad * input.fZN;
        output.longitudinalForceN = p.cSx * input.longitudinalSlip * input.fZN;
        output.selfAligningMomentNm = 0.0;
    }
}
