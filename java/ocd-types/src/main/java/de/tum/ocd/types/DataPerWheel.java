package de.tum.ocd.types;

/**
 * Mutable per-wheel container, the Java counterpart of {@code tam::types::common::DataPerWheel}.
 *
 * <p>Instances are meant to be allocated once and reused: the simulation hot path must not
 * allocate, so all operations write into an existing instance instead of returning a new one.
 */
public final class DataPerWheel {
    public double frontLeft;
    public double frontRight;
    public double rearLeft;
    public double rearRight;

    public DataPerWheel() {}

    public DataPerWheel(double frontLeft, double frontRight, double rearLeft, double rearRight) {
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.rearLeft = rearLeft;
        this.rearRight = rearRight;
    }

    public void fill(double value) {
        frontLeft = value;
        frontRight = value;
        rearLeft = value;
        rearRight = value;
    }

    public void set(double frontLeft, double frontRight, double rearLeft, double rearRight) {
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.rearLeft = rearLeft;
        this.rearRight = rearRight;
    }

    public void setFrontAndRear(double front, double rear) {
        set(front, front, rear, rear);
    }

    public void copyFrom(DataPerWheel other) {
        set(other.frontLeft, other.frontRight, other.rearLeft, other.rearRight);
    }
}
