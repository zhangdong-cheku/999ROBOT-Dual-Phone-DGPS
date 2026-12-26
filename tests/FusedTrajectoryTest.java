package com.robot999.dgps;

import com.robot999.dgps.RawGnssTypes.BaselineSolution;
import com.robot999.dgps.RawGnssTypes.GnssEpoch;
import com.robot999.dgps.RawGnssTypes.PrecisionGrade;
import java.util.*;
import static com.robot999.dgps.DgpsEngineAccuracyTest.*;

/**
 * Deterministic end-to-end replay, using the same orbit/noise generator as the
 * DGPS benchmark. The only truth supplied to either estimator is the start point.
 */
public final class FusedTrajectoryTest {
    private static final long STEP_NS = 20_000_000L;
    private static final int HZ = 50;

    /** A smooth, non-circular robot track after an initial four-second standstill. */
    private static double[] position(double t) {
        double u = Math.max(0, t - 4);
        return new double[]{4.8 * (1 - Math.cos(.16 * u)), .5 + 2.4 * (1 - Math.cos(.25 * u)), 0};
    }

    public static void main(String[] args) {
        Random gnss = new Random(20261223), imu = new Random(999);
        List<SimSat> satellites = buildRealisticSkyConstellation(gnss);
        double[] base = BroadcastEphemeris.llaToEcef(REF_LAT, REF_LON, REF_ALT);
        DgpsEngine dgps = new DgpsEngine();
        FusionEngine fusion = new FusionEngine();
        EpochMatcher matcher = new EpochMatcher();
        dgps.triggerKnownOriginCalibration(0, .5, 0);
        fusion.origin(1_000_000_000L, 0, .5, 0);
        List<BaselineSolution> fused = new ArrayList<>();
        List<double[]> truth = new ArrayList<>();
        int ddUpdates = 0;
        double outagePeak = 0;

        for (int step = 0; step <= 101 * HZ; step++) {
            long now = 1_000_000_000L + step * STEP_NS;
            double t = step / (double) HZ;
            int k = step / HZ, tick = step % HZ;
            if (step > 0) {
                // 50 Hz ENU IMU. Fixed residual bias + white noise, independent of the GNSS generator.
                double u = t - 4.01;
                double ae = u > 0 ? 4.8 * .16 * .16 * Math.cos(.16 * u) : 0;
                double an = u > 0 ? 2.4 * .25 * .25 * Math.cos(.25 * u) : 0;
                fusion.motion(now, ae + .009 + .055 * imu.nextGaussian(),
                        an - .008 + .055 * imu.nextGaussian(), .08 * imu.nextGaussian(),
                        .02, u <= 0, 0);
            }
            // Base samples 35 ms earlier. Both frames become available 60 ms after the
            // Rover measurement. Alternate arrival order. Simulate a lost Base packet
            // at 42 s, then complete loss of Rover satellites from 92 through 99 s.
            if (tick == 3) {
                double tow = 100100 + k;
                double[] r = position(k);
                double[] rover = enuToEcef(r[0], r[1], r[2], base);
                GnssEpoch b = synthesizePhoneEpoch(k+1, tow-.035, base, base, 8400+2.1*k, 2.1,
                        satellites, gnss, false, true, null, false);
                GnssEpoch mobile = synthesizePhoneEpoch(k+1, tow, rover, base, -3200-1.6*k, -1.6,
                        k >= 92 && k < 100 ? Collections.emptyList() : satellites, gnss, true, true, null, false);
                byte[] packet = DgpsFrameCodec.encodeBinary(b);
                GnssEpoch remote = DgpsFrameCodec.decodeBinary(packet, packet.length);
                assert remote != null;
                boolean baseFirst = (k % 2) == 0 && k != 42;
                EpochMatcher.Pair first = matcher.offer(baseFirst, baseFirst ? remote : mobile, now - STEP_NS);
                assert first == null : "stale 1 Hz pair";
                EpochMatcher.Pair pair = k == 42 ? null : matcher.offer(!baseFirst, baseFirst ? mobile : remote, now);
                if (k != 42) {
                    assert pair != null;
                    BaselineSolution s = dgps.processEpochPair(pair.base, pair.rover);
                    if (k >= 92 && k < 100) {
                        assert s == null : "empty GNSS must not renew fusion";
                    } else {
                        assert s != null;
                        if (k == 100) assert !s.ambiguityFixedOrCalibrated && s.tdcpUsedCount == 0;
                        boolean accepted = fusion.differential(pair.rover.elapsedRealtimeNanos, s);
                        assert accepted : "unexpected DGPS rejection at " + k;
                        ddUpdates++;
                    }
                }
            }
            if (step % 5 != 0) continue;
            BaselineSolution output = fusion.snapshot(now);
            if (t >= 4 && t < 92) {
                assert output != null : "missing output at " + t;
                double[] target = position(t);
                fused.add(output);
                truth.add(target);
                if (t >= 42 && t < 43.1) {
                    outagePeak = Math.max(outagePeak, Math.hypot(output.eastM-target[0], output.northM-target[1]));
                    if (t >= 42.7) assert output.grade == PrecisionGrade.DEGRADED && !fusion.measured();
                }
            }
            if (t == 43.2) assert output.ambiguityFixedOrCalibrated && fusion.measured();
            if (t == 99) assert output == null : "prediction must expire";
            if (t == 100.2) assert output != null && output.grade != PrecisionGrade.CM_GRADE;
        }
        PrecisionJudge.GroundTruthEvaluation ev = PrecisionJudge.evaluateAgainstGroundTruthEnu(fused, truth);
        System.out.printf(Locale.US,
                "[Fused simulation] 10 Hz / t=[4,92) / n=%d, horizontal RMSE=%.3f m, P95=%.3f m, missed-update peak=%.3f m%n",
                ev.sampleCount, ev.rmse2dM, ev.r95EmpiricalM, outagePeak);
        assert ddUpdates == 92 && fused.size() == 880;
        assert ev.rmse2dM < .12 && ev.r95EmpiricalM < .22 && outagePeak < .50;
    }
}
