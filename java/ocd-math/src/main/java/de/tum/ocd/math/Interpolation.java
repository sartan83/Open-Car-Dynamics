package de.tum.ocd.math;

/** Numerical helpers migrated from {@code tum_helpers_cpp/numerical.hpp}. */
public final class Interpolation {
    private Interpolation() {}

    /**
     * Linear interpolation replicating {@code numpy.interp} and
     * {@code tam::helpers::numerical::interp}.
     *
     * <p>{@code xp} has to be monotonically increasing. Values outside the support are clamped to
     * the first/last element of {@code fp}.
     */
    public static double interp(double x, double[] xp, double[] fp) {
        if (xp.length != fp.length) {
            throw new IllegalArgumentException("interp: xp.length != fp.length");
        }
        if (x < xp[0]) {
            return fp[0];
        }
        if (x > xp[xp.length - 1]) {
            return fp[fp.length - 1];
        }
        int i = findBottomIndex(xp, x);
        return fp[i] + ((x - xp[i]) / (xp[i + 1] - xp[i])) * (fp[i + 1] - fp[i]);
    }

    /**
     * Index of the interpolation segment start, replicating
     * {@code tam::helpers::numerical::find_bottom_idx} (a {@code std::lower_bound} shifted by one).
     */
    private static int findBottomIndex(double[] xp, double x) {
        int low = 0;
        int high = xp.length;
        while (low < high) {
            int mid = (low + high) >>> 1;
            if (xp[mid] < x) {
                low = mid + 1;
            } else {
                high = mid;
            }
        }
        return low == 0 ? 0 : low - 1;
    }
}
