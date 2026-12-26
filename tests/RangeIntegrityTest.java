package com.robot999.dgps;

import java.util.Locale;
import java.util.Random;

import com.robot999.dgps.FusionEngine.Source;
import static com.robot999.dgps.FusionEngine.Source.*;

public final class RangeIntegrityTest {
    private static final long S = 1_000_000_000L, T = 80 * S;

    private static RangeIntegrity stable(Source src, double m, double sigma) {
        RangeIntegrity r = new RangeIntegrity();
        for (int i = 1; i <= 6; i++)
            assert r.adjust(src, T - (7 - i) * (src == RSSI ? 3 * S / 2 : S / 5), m, sigma) == sigma;
        return r;
    }

    private static void gates() {
        RangeIntegrity r = stable(UWB, 3, .14);
        assert Double.isNaN(r.adjust(UWB_VECTOR, T, 3.6, .14)); // positive tail
        assert Double.isFinite(r.adjust(UWB, T + S / 5, 2.4, .14)); // negative tail softer
        assert r.adjust(UWB, T + 2 * S / 5, 3, .14) == .14;
        assert Double.isNaN(r.adjust(UWB_VECTOR, T + 2 * S / 5, 3, .14));
        assert Double.isNaN(r.adjust(UWB_VECTOR, T + 2 * S / 5 + S / 10, 3, .14));
        assert Double.isNaN(r.adjust(UWB, T, 3, .14));
        assert Double.isNaN(r.adjust(UWB, T + S, Double.NaN, .14));
        assert Double.isNaN(r.adjust(UWB, T + S, 3, 0));
        assert r.adjust(UWB_VECTOR, T + S, 3, .14) == .14;
        r.reset();
        assert r.adjust(UWB, T, 10, .14) == .14;
        assert r.adjust(CS, T, 4, .45) == .45;
        assert r.adjust(OPTICAL, T, 1.2, .1) == .1;
        assert r.adjust(ACOUSTIC, T, 1.2, .2) == .2;

        r = stable(UWB, 3, .14);
        for (int i = 0; i < 4; i++) assert Double.isNaN(r.adjust(UWB, T + i * S / 5, 20, .14));
        assert r.adjust(UWB, T + 5 * S, 20, .14) == .14;
        r = stable(CS, 5, .45);
        assert Double.isNaN(r.adjust(CS, T, 8, .45));
        assert Double.isNaN(r.adjust(CS, T + S / 5, 1, .45));
        assert r.adjust(CS, T + 2 * S / 5, 5, .45) == .45;
        // Smaller jump within the two-sided gate, but without a CS neighbour.
        r = new RangeIntegrity();
        for (int i = 3; i >= 1; i--) assert r.adjust(CS, T - i * S / 8, 6, .45) == .45;
        assert Double.isNaN(r.adjust(CS, T, 7.9, .45));
        r = stable(RTT, 10, .8);
        assert r.adjust(RTT, T, 12, .8) > .8;
        assert Double.isNaN(r.adjust(RTT, T + S / 5, 4, .8));
        assert r.adjust(RTT, T + 2 * S / 5, 10, .8) == .8;
        r = stable(RSSI, 2, 4);
        assert Double.isNaN(r.adjust(RSSI, T, 24, 18));
        r = stable(RSSI, 12, 9);
        assert r.adjust(RSSI, T, .5, 3.1) > 3.1;
        r = new RangeIntegrity();
        for (int k = 0; k < 32; k++)
            assert Math.abs(r.adjust(UWB, T + k * S / 5, 1 + .4 * k, .14) - .14) < 1e-10;
        // High scatter around a steady range must never increase its weight.
        r = new RangeIntegrity();
        for (int k = 0; k < 7; k++)
            assert r.adjust(RTT, T + k * S, new double[]{8, 6.8, 9.2, 8, 9.2, 6.8, 8}[k], .8) >= .8;
        assert r.adjust(RTT, T + 7 * S, 8, .8) > .8;
    }

    private static void fusion() {
        FusionEngine f = new FusionEngine();
        double[] ray = {-1, 0, 0};
        f.origin(T, 3, 0, 0);
        for (int i = 1; i <= 5; i++) assert f.range(UWB, T + i * S / 5, 3, .14);
        // Same physical sample must not gain weight through the vector path.
        assert !f.directional(UWB_VECTOR, T + S, 3, .14, ray);
        assert !f.directional(UWB_VECTOR, T + 6 * S / 5, 3.7, .14, ray);
        assert f.directional(UWB_VECTOR, T + 7 * S / 5, 3, .14, ray);
        assert !f.range(UWB, T + 7 * S / 5, 3, .14);
        assert f.directional(UWB_VECTOR, T + 8 * S / 5, 3, .14, null);
        assert Math.abs(f.snapshot(T + 8 * S / 5).eastM - 3) < 1e-8;
        f.origin(T + 9 * S / 5, 7, 0, 0);
        assert f.range(UWB, T + 2 * S, 7, .14);
    }

    private static double sq(double x) { return x * x; }

    // Paired one-dimensional update, same independent prior on both arms for EVERY epoch.
    // A rejected observation leaves the prior intact and still counts against RMSE.
    private static void compare(Source src, long step, double nominal, double error) {
        RangeIntegrity integrity = new RangeIntegrity();
        Random rng = new Random(46);
        final int count = 800;
        double before = 0, after = 0, priorSd = src == RSSI ? 3 : 1;
        int veto = 0, soft = 0, falseVeto = 0, cleanSoft = 0;
        for (int i = 1; i <= count; i++) {
            double truth = 10 + .7 * Math.sin(.45 * i * step * 1e-9);
            double prior = truth + priorSd * rng.nextGaussian();
            boolean disturbed = i % 20 == 0;
            double noise = rng.nextGaussian();
            double range = truth + .4 * nominal * noise;
            if (src == RSSI) range = disturbed ? .4 : truth * Math.exp(.2 * noise);
            else if (disturbed) range += src != UWB && i % 40 == 0 ? -error : error;
            double sigma = src == RSSI ? Math.hypot(3, .72 * range) : nominal;
            double adjusted = integrity.adjust(src, T + i * step, range, sigma);
            double raw = prior + (range - prior) / (1 + sq(sigma / priorSd));
            double checked = prior;
            if (Double.isNaN(adjusted)) {
                if (disturbed) veto++; else falseVeto++;
            } else {
                assert adjusted >= sigma;
                if (adjusted > sigma) { if (disturbed) soft++; else cleanSoft++; }
                checked += (range - prior) / (1 + sq(adjusted / priorSd));
            }
            before += sq(raw - truth);
            after += sq(checked - truth);
        }
        System.out.printf(Locale.ROOT, "%s paired RMSE %.4f -> %.4f m, veto %d, soft %d, clean veto %d, clean soft %d%n",
                src, Math.sqrt(before / count), Math.sqrt(after / count), veto, soft, falseVeto, cleanSoft);
        assert after < before && veto + soft >= 30 && falseVeto <= 8;
    }

    public static void main(String[] args) {
        gates();
        fusion();
        compare(UWB, S / 5, .14, 1.6);
        compare(RTT, S, .9, 6.5);
        compare(CS, S / 4, .45, 2.7);
        compare(RSSI, 3 * S / 2, 0, 0);
        System.out.println("[PASS] Range integrity: shared UWB, motion, stale history, CS, RTT, RSSI");
    }
}
