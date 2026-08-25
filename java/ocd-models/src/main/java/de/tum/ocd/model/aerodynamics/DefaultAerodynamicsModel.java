package de.tum.ocd.model.aerodynamics;

import de.tum.ocd.math.Interpolation;
import de.tum.ocd.model.AerodynamicsModel;
import de.tum.ocd.types.AeroModelInput;
import de.tum.ocd.types.AeroModelOutput;

/** Counterpart of {@code tam::ocd::aerodynamics::DefaultAerodynamicsModel}. */
public final class DefaultAerodynamicsModel implements AerodynamicsModel {
    /** Parameters of the default aerodynamics model. */
    public static final class Parameters {
        public double airDensityKgpm3 = 1.225;
        public double cD = 1.0;
        public double cL = -1.5;
        public double aM2 = 1.0;
        public double dAeroCenterCogM = 0.0;
        public double[] cLVelocityScalingVelMps = {0.0, 100.0};
        public double[] cLVelocityScalingDeltaCL = {0.0, 0.0};
        public double[] pitchAeroCenterTranslationPitchRad = {-Math.PI, Math.PI};
        public double[] pitchAeroCenterTranslationM = {0.0, 0.0};
    }

    private final Parameters p = new Parameters();

    public Parameters parameters() {
        return p;
    }

    @Override
    public void evaluate(AeroModelInput u, AeroModelOutput out) {
        final double vxRelMps = u.vxMps - u.windMps.x;
        final double vyRelMps = u.vyMps - u.windMps.y;

        final double deltaCl =
                Interpolation.interp(vxRelMps, p.cLVelocityScalingVelMps, p.cLVelocityScalingDeltaCL);
        final double aeroCenterTranslationM =
                Interpolation.interp(
                        u.pitchAngleRad,
                        p.pitchAeroCenterTranslationPitchRad,
                        p.pitchAeroCenterTranslationM);

        final double fx =
                -0.5 * p.cD * p.airDensityKgpm3 * p.aM2 * (vxRelMps * vxRelMps) * sign(vxRelMps);
        final double fy =
                -0.5 * p.cD * p.airDensityKgpm3 * p.aM2 * (vyRelMps * vyRelMps) * sign(vyRelMps);
        final double fz = 0.5 * (p.cL + deltaCl) * p.airDensityKgpm3 * p.aM2 * (vxRelMps * vxRelMps);

        out.forceCogN.set(fx, fy, fz);
        out.torqueNm.set(0.0, -fz * (p.dAeroCenterCogM + aeroCenterTranslationM), 0.0);
    }

    /** Sign convention of the C++ model: zero counts as positive. */
    private static int sign(double x) {
        return x < 0 ? -1 : 1;
    }
}
