package de.tum.ocd.types;

/** Counterpart of {@code tam::ocd::types::ExternalInfluences}. */
public final class ExternalInfluences {
    public final Vector3D externalForceN = new Vector3D();
    public final Vector3D externalTorqueNm = new Vector3D();
    public final Vector3D windMps = new Vector3D();
    public final DataPerWheel zHeightRoadM = new DataPerWheel();
    public final DataPerWheel lambdaMue = new DataPerWheel(1.0, 1.0, 1.0, 1.0);

    public void reset() {
        externalForceN.set(0, 0, 0);
        externalTorqueNm.set(0, 0, 0);
        windMps.set(0, 0, 0);
        zHeightRoadM.fill(0.0);
        lambdaMue.fill(1.0);
    }
}
