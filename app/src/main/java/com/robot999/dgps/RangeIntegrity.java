package com.robot999.dgps;

import java.util.Arrays;
import java.util.EnumMap;

import com.robot999.dgps.FusionEngine.Source;

/**
 * Per-pair scalar range integrity, upstream of fusion. All times are monotonic ns.
 * Only actual inlier observations enter a window. No position or synthetic range
 * is produced, including at startup, during outages or after a history reset.
 */
final class RangeIntegrity {
    private static final int N = 7;
    private static final double MAX_RADIAL_SPEED = 2.5; // walking/slow robot model, m/s
    private final EnumMap<Source, Window> windows = new EnumMap<>(Source.class);

    void reset() { windows.clear(); }

    /** Returns a standard deviation in metres >= sigma, or NaN to veto this observation. */
    double adjust(Source src, long t, double meters, double sigma) {
        if (src == null || t <= 0 || !(meters > .03 && meters < 300 && sigma > 0 && sigma < 100))
            return Double.NaN;
        if (src == Source.UWB_VECTOR) src = Source.UWB;
        if (src != Source.UWB && src != Source.CS && src != Source.RTT && src != Source.RSSI)
            return sigma; // Optical and acoustic checks operate on their original signals.
        Window w = windows.get(src);
        if (w == null) windows.put(src, w = new Window());
        return w.check(src, t, meters, sigma);
    }

    private static final class Window {
        final long[] time = new long[N];
        final double[] range = new double[N], work = new double[N * (N - 1) / 2];
        int n;
        long last;

        double check(Source src, long t, double m, double sd) {
            long spacing = src == Source.RSSI ? 1_000_000_000L : 125_000_000L;
            if (last != 0 && t - last < spacing) return Double.NaN;
            last = t;
            // Age from last trusted reading, not last callback. Never lock out a changed scene.
            if (n > 0 && t - time[n - 1] > (src == Source.RSSI ? 6_000_000_000L : 4_000_000_000L))
                n = 0;
            if (n >= 3) {
                double dt = (t - time[n - 1]) * 1e-9;
                if (src == Source.RSSI) {
                    // Path loss maps a dB change to a distance ratio. Test inter-window
                    // changes after crediting plausible travel, not additive metre noise.
                    double prev = range[n - 1], travel = MAX_RADIAL_SPEED * dt;
                    double ratio = Math.max(prev, m) / (Math.min(prev, m) + travel);
                    if (ratio > 3.5) return Double.NaN;
                    if (ratio > 1.8) return sd * ratio;
                } else {
                    // Median pairwise slope (Theil-Sen). Estimate scatter *after* detrending.
                    int k = 0;
                    for (int i = 0; i < n; i++) for (int j = 0; j < i; j++)
                        work[k++] = (range[i] - range[j]) / ((time[i] - time[j]) * 1e-9);
                    double speed = Math.max(-MAX_RADIAL_SPEED, Math.min(MAX_RADIAL_SPEED, median(k)));
                    for (int i = 0; i < n; i++) work[i] = range[i] + speed * ((t - time[i]) * 1e-9);
                    double predicted = median(n);
                    for (int i = 0; i < n; i++) work[i] = Math.abs(work[i] - predicted);
                    sd = Math.max(sd, 1.4826 * median(n));
                    double residual = m - predicted;
                    // Limit the influence of extrapolation after turns or long callback gaps.
                    double scale = Math.hypot(sd, Math.min(MAX_RADIAL_SPEED * dt, .75 * dt * dt));
                    double z = Math.abs(residual) / scale;
                    boolean excess = src == Source.UWB && residual > 0;
                    if (z > (excess ? 3.5 : 4.5)) return Double.NaN;
                    if (src == Source.CS) {
                        // A CS return needs at least one nearby recent range, even if
                        // the fitted trend alone would have admitted a phase outlier.
                        boolean neighbor = false;
                        for (int i = n - 1; i >= n - 3; i--) {
                            double travel = MAX_RADIAL_SPEED * ((t - time[i]) * 1e-9);
                            if (Math.abs(m - range[i]) <= travel + 2 * sd) neighbor = true;
                        }
                        if (!neighbor) return Double.NaN;
                    }
                    double soft = excess ? 1.5 : 2.0;
                    if (z > soft) return sd * z / soft;
                }
            }
            if (n == N) {
                System.arraycopy(time, 1, time, 0, N - 1);
                System.arraycopy(range, 1, range, 0, N - 1);
                n--;
            }
            time[n] = t;
            range[n++] = m;
            return sd;
        }

        double median(int count) {
            Arrays.sort(work, 0, count);
            return .5 * (work[(count - 1) / 2] + work[count / 2]);
        }
    }
}
