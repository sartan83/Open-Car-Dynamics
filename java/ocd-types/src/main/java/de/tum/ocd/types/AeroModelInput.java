package de.tum.ocd.types;

/** Counterpart of {@code tam::ocd::types::AeroModelInput}, reused across evaluations. */
public final class AeroModelInput {
    public double vxMps;
    public double vyMps;
    public double pitchAngleRad;
    public double zM;
    public final Vector3D windMps = new Vector3D();
}
