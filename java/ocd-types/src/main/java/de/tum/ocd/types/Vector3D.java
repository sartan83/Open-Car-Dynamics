package de.tum.ocd.types;

/** Mutable 3D vector, counterpart of {@code tam::types::common::Vector3D<double>}. */
public final class Vector3D {
    public double x;
    public double y;
    public double z;

    public Vector3D() {}

    public Vector3D(double x, double y, double z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    public void set(double x, double y, double z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    public void copyFrom(Vector3D other) {
        set(other.x, other.y, other.z);
    }
}
