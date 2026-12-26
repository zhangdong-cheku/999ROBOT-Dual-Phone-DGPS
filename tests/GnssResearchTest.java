package com.robot999.dgps;

import com.robot999.dgps.RawGnssTypes.BaselineSolution;
import com.robot999.dgps.RawGnssTypes.GnssEpoch;
import com.robot999.dgps.RawGnssTypes.SatObs;
import com.robot999.dgps.RawGnssTypes.SignalBand;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/** Deterministic injection tests for a single GPS L5 band. All truths and clocks are synthetic. */
public final class GnssResearchTest {
    private static final double[][] SKY = {
            {72, 57}, {18, 48}, {89, 25}, {139, 67}, {193, 34}, {235, 75}, {274, 23}, {332, 45}
    };
    private static final double E = 2.3, N = -1.0, U = .2;

    // At latitude and longitude zero, (x,y,z) ECEF axes point along (Up,East,North).
    private static GnssEpoch epoch(int k, double offset, boolean rover, Random noise,
                                  double codeBias, double adrBias, double pivotRate, int phaseId) {
        List<SatObs> signals = new ArrayList<>();
        for (int i = 0; i < SKY.length; i++) {
            double az = Math.toRadians(SKY[i][0]), el = Math.toRadians(SKY[i][1]);
            double e = Math.sin(az) * Math.cos(el), n = Math.cos(az) * Math.cos(el), u = Math.sin(el);
            double clock = rover ? 13.0 + 27.0 * k : -8.0 - 6.0 * k;
            double range = 21e6 + clock - (rover ? e * E + n * N + u * U : 0);
            double codeNoise = noise == null ? 0.0 : noise.nextGaussian() * .65 / u;
            // The high-C/N0 signal with svid 1 normally wins pivot selection.
            signals.add(new SatObs(1, i + 1, SignalBand.GPS_L5,
                    range + codeNoise + (i == 0 ? codeBias : 0), .65 / u,
                    range + (i + 1 == phaseId ? adrBias : 0), .005, noise == null ? 1 : 0,
                    i == 0 ? pivotRate : 0, i == 0 ? 49 : 42, SKY[i][1], SKY[i][0], true,
                    6378137.0 + 21e6 * u, 21e6 * e, 21e6 * n));
        }
        return new GnssEpoch(k, 200 + k + offset, k * 1000000000L, 0, true, 0, 0, 0, signals);
    }

    private static double codeRmse(double injectedBiasM) {
        DgpsEngine engine = new DgpsEngine();
        Random noise = new Random(777);
        double sum = 0;
        for (int k = 0; k < 32; k++) {
            GnssEpoch base = epoch(k, 0, false, noise, 0, 0, 0, 0);
            GnssEpoch rover = epoch(k, 0, true, noise, k >= 12 ? injectedBiasM : 0, 0, 0, 0);
            BaselineSolution s = engine.processEpochPair(base, rover);
            assert s != null && s.carrierLockedCount == 0 && s.commonSignalCount == 8;
            if (k >= 12) sum += Math.pow(s.eastM - E, 2) + Math.pow(s.northM - N, 2);
        }
        return Math.sqrt(sum / 20);
    }

    private static BaselineSolution fault(int phaseId, double jump, double badRate, double age) {
        DgpsEngine engine = new DgpsEngine();
        engine.triggerKnownOriginCalibration(E, N, U);
        BaselineSolution injection = null;
        for (int k = 0; k < 12; k++) {
            GnssEpoch base = epoch(k, 0, false, null, 0, 0, k == 8 ? badRate : 0, 0);
            GnssEpoch rover = epoch(k, age, true, null, 0, k >= 8 ? jump : 0, 0, phaseId);
            BaselineSolution s = engine.processEpochPair(base, rover);
            assert s != null && s.commonSignalCount == 8;
            if (k == 7 || k == 11) {
                assert s.ambiguityFixedOrCalibrated && s.carrierLockedCount == 8 && s.tdcpUsedCount == 7;
                assert Math.hypot(s.eastM - E, s.northM - N) < .002;
            }
            if (k == 8) injection = s;
        }
        return injection;
    }

    private static void checkRate() {
        assert SatObs.checkedRateMps(-123.0, .03) == -123.0;
        assert Double.isNaN(SatObs.checkedRateMps(3, 0));
        assert Double.isNaN(SatObs.checkedRateMps(3, Double.NaN));
        assert Double.isNaN(SatObs.checkedRateMps(Double.POSITIVE_INFINITY, .1));
        double missing = SatObs.checkedRateMps(3, .51);
        assert Double.isNaN(missing);
        byte[] frame = DgpsFrameCodec.encodeBinary(epoch(0, 0, false, null, 0, 0, missing, 0));
        GnssEpoch remote = DgpsFrameCodec.decodeBinary(frame, frame.length);
        assert remote != null && Double.isNaN(remote.observations.get(0).dopplerRangeRateMps);
        for (double age : new double[]{0, .035}) {
            GnssEpoch rover = epoch(0, age, true, null, 0, 0, 0, 0);
            BaselineSolution s = new DgpsEngine().processEpochPair(remote, rover);
            assert s != null && s.commonSignalCount == (age == 0 ? 8 : 7);
        }
    }

    public static void main(String[] args) {
        checkRate();
        double clean = codeRmse(0), reflected = codeRmse(35);
        BaselineSolution rate = fault(0, 0, 7, .035);
        BaselineSolution slip = fault(1, 1.35, 0, 0);
        BaselineSolution small = fault(2, .30, 0, 0);
        System.out.printf(Locale.US, "[GNSS injection] code RMSE clean=%.3f m, reflection=%.3f m, "
                        + "TDCP rows (rate/slip/small)=%d/%d/%d, rate horizontal error=%.4f m%n",
                clean, reflected, rate.tdcpUsedCount, slip.tdcpUsedCount, small.tdcpUsedCount,
                Math.hypot(rate.eastM - E, rate.northM - N));
        assert clean < 2 && reflected < 2 && reflected < clean + .6;
        assert rate.carrierLockedCount == 7 && rate.tdcpUsedCount == 6 && rate.ambiguityFixedOrCalibrated;
        assert slip.carrierLockedCount == 7 && slip.tdcpUsedCount == 6 && slip.ambiguityFixedOrCalibrated;
        assert small.tdcpUsedCount == 0 : "inconsistent redundant TDCP must not update velocity";
    }
}
