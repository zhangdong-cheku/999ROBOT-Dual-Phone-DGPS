package com.robot999.dgps;

import java.util.Arrays;

/** Per-phone observation checks. Timestamps use elapsedRealtimeNanos. */
final class MotionIntegrity {
    private MotionIntegrity() {}

    /** Joint linear-acceleration and angular-rate energy. Even perfect quiet
     * cannot distinguish rest from constant velocity without external data. */
    static final class QuietWindow {
        private static final long WINDOW = 600_000_000L;
        // A bin holds the worst sample in 10 ms. Android's rates are hints.
        private final long[] times = new long[64];
        private final double[] energy = new double[times.length];
        private int first, count;
        private long last;

        void clear() { first = count = 0; last = 0; }

        boolean accept(long ns, double linear, double gyro) {
            if (ns <= last) return false;
            if (ns - last > 120_000_000L) clear();
            last = ns;
            if (!(linear >= 0 && linear <= .12 && gyro >= 0 && gyro <= .045)) {
                count = 0;
                return false;
            }
            double e = linear * linear / (.08 * .08) + gyro * gyro / (.022 * .022);
            long start = ns - WINDOW;
            while (count > 1 && times[(first + 1) % times.length] <= start) {
                first = (first + 1) % times.length;
                count--;
            }
            int i = (first + count) % times.length;
            int prev = (i + times.length - 1) % times.length;
            if (count > 0 && ns - times[prev] < 10_000_000L) {
                energy[prev] = Math.max(energy[prev], e);
            } else {
                times[i] = ns;
                energy[i] = e;
                count++;
            }
            if (count < 6 || times[first] > start) return false;
            // Weight by elapsed time to avoid oversampling bursts.
            double total = 0;
            long end = ns;
            for (int k = count - 1; k >= 0; k--) {
                int j = (first + k) % times.length;
                long t = Math.max(times[j], start);
                total += energy[j] * (end - t);
                end = t;
            }
            return total < WINDOW;
        }
    }

    /** Field norm and dip consistency plus delayed readmission after interference.
     * Positive dip points down. The unit up vector is expressed in phone axes. */
    static final class MagneticGate {
        private long last, since;
        private double reference, inclination, candidate, candidateDip;
        private boolean locked, trusted;

        void clear() {
            last = since = 0;
            reference = candidate = 0;
            locked = trusted = false;
        }

        boolean ready() { return trusted; }

        void model(double microTesla, double degrees) {
            if (!(microTesla >= 18 && microTesla <= 80 && Math.abs(degrees) <= 90)) return;
            if (reference == 0 || !matches(microTesla, degrees, reference, inclination)) {
                since = 0;
                trusted = false;
            }
            reference = microTesla;
            inclination = degrees;
        }

        private static boolean matches(double b, double dip, double b0, double dip0) {
            return Math.abs(b - b0) <= .10 * b0 && Math.abs(dip - dip0) <= 10;
        }

        boolean accept(long ns, boolean accurate, float[] m, float[] up, int offset) {
            if (ns <= last) return false;
            if (ns - last > 250_000_000L) since = 0;
            last = ns;
            if (!accurate || up == null) return reject();
            double x = up[offset], y = up[offset + 1], z = up[offset + 2];
            double g = Math.sqrt(x*x + y*y + z*z);
            double b = Math.sqrt(m[0]*m[0] + m[1]*m[1] + m[2]*m[2]);
            if (!(g > .5 && b >= 18 && b <= 80)) return reject();
            double vertical = (x*m[0] + y*m[1] + z*m[2]) / g;
            if (!(b*b - vertical*vertical >= 8*8)) return reject();
            double dip = Math.toDegrees(-Math.asin(vertical / b));
            if (reference > 0) {
                if (!matches(b, dip, reference, inclination)) return reject();
            } else if (candidate == 0 || !matches(b, dip, candidate, candidateDip)) {
                // Before GNSS, learn only the first stable local field. A motor
                // running from startup can bias it; the geomagnetic model wins.
                if (locked) return reject();
                candidate = b;
                candidateDip = dip;
                since = 0;
            }
            if (since == 0) since = ns;
            trusted = ns - since >= 500_000_000L;
            if (trusted) locked = true;
            return trusted;
        }

        private boolean reject() {
            since = 0;
            trusted = false;
            return false;
        }
    }

    /** Causal Hampel check on five raw hPa samples, including the current one.
     * Return the original timestamped sample, or NaN. A real step can recover
     * once the new level dominates the window. Both phones run this locally. */
    static final class PressureGate {
        private final double[] values = new double[5], scratch = new double[5];
        private int next, count;
        private long last;

        void clear() { next = count = 0; last = 0; }

        double accept(long ns, double hPa) {
            if (ns <= last || !(hPa > 300 && hPa < 1100)) return Double.NaN;
            if (ns - last > 1_500_000_000L) clear();
            last = ns;
            values[next] = hPa;
            next = (next + 1) % values.length;
            if (count < values.length) count++;
            if (count < values.length) return Double.NaN;
            System.arraycopy(values, 0, scratch, 0, values.length);
            Arrays.sort(scratch);
            double median = scratch[2];
            for (int i = 0; i < values.length; i++) scratch[i] = Math.abs(values[i] - median);
            Arrays.sort(scratch);
            double mad = scratch[2];
            double threshold = Math.max(.12, 3.5 * 1.4826 * mad);
            return mad <= .12 && Math.abs(hPa - median) <= threshold ? hPa : Double.NaN;
        }
    }
}
