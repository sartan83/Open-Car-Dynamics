package de.tum.ocd.types;

/** Counterpart of {@code tam::ocd::types::TireModelInput}, reused across evaluations. */
public final class TireModelInput {
    public double longitudinalSlip;
    public double slipAngleRad;
    public double fZN;
    public double gammaRad;

    public void set(double longitudinalSlip, double slipAngleRad, double fZN, double gammaRad) {
        this.longitudinalSlip = longitudinalSlip;
        this.slipAngleRad = slipAngleRad;
        this.fZN = fZN;
        this.gammaRad = gammaRad;
    }
}
