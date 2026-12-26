package com.robot999.dgps;

import com.robot999.dgps.RawGnssTypes.BaselineSolution;
import com.robot999.dgps.RawGnssTypes.GnssEpoch;
import com.robot999.dgps.RawGnssTypes.PrecisionGrade;
import com.robot999.dgps.RawGnssTypes.SatObs;
import com.robot999.dgps.RawGnssTypes.SignalBand;

import java.util.ArrayList;
import java.util.List;

/** Synthetic integrity cases, separate from the orbit/noise accuracy benchmark. Run with -ea. */
public final class GnssIntegrityTest {
    private static final double[][] SKY = {{0, 79}, {60, 30}, {125, 48}, {194, 37}, {255, 61}, {326, 22}};

    private static SatObs obs(int id, SignalBand band, double az, double el, int state, double rate) {
        return new SatObs(1, id, band, 21e6, 1, 21e6 + id, 0.008, state,
                rate, 44, el, az, false, 0, 0, 0);
    }

    private static List<SatObs> sky(int state) {
        List<SatObs> out = new ArrayList<>();
        for (int i = 0; i < SKY.length; i++) {
            out.add(obs(i+1, SignalBand.GPS_L1, SKY[i][0], SKY[i][1], state, 0));
            out.add(obs(i+1, SignalBand.GPS_L5, SKY[i][0], SKY[i][1], state, 0));
        }
        return out;
    }

    private static GnssEpoch epoch(double tow, int clock, List<SatObs> obs) {
        return new GnssEpoch((long) tow, tow, 0, clock, false, 0, 0, 0, obs);
    }

    private static BaselineSolution pair(DgpsEngine e, double t, int baseClock, int roverClock, int adr) {
        return e.processEpochPair(epoch(t, baseClock, sky(1)), epoch(t + 0.02, roverClock, sky(adr)));
    }

    private static DgpsEngine anchored(double t) {
        DgpsEngine e = new DgpsEngine();
        e.triggerKnownOriginCalibration(0, 0, 0);
        for (int i = 0; i < 3; i++) {
            BaselineSolution s = pair(e, t + i, 0, 0, 1);
            assert s != null && s.ambiguityFixedOrCalibrated == (i == 2);
            assert e.getCalibrationEpochsRemaining() == 2 - i;
            assert pair(e, t + i, 0, 0, 1) == null : "a duplicate must not count as another epoch";
        }
        assert e.getJudge().getRecentWindowSnapshot().size() == 3;
        return e;
    }

    private static void assertCold(BaselineSolution s) {
        assert s != null && !s.ambiguityFixedOrCalibrated && s.tdcpUsedCount == 0;
        assert s.grade != PrecisionGrade.CM_GRADE;
    }

    public static void main(String[] args) {
        assert SignalBand.classify(1, 1575.42e6) == SignalBand.GPS_L1;
        assert SignalBand.classify(5, 1561.098e6) == SignalBand.BDS_B1I;
        assert SignalBand.classify(6, 1176.45e6) == SignalBand.GAL_E5A;
        assert SignalBand.classify(1, 1227.60e6) == null;
        assert SignalBand.classify(6, 1207.14e6) == null;
        assert SignalBand.classify(5, Double.NaN) == null;
        assert !obs(1, SignalBand.GPS_L1, 0, 50, 1 | 16, 0).isCarrierContinuous();
        assert obs(1, SignalBand.GPS_L1, 0, 50, 1 | 16 | 8, 0).isHalfCycleResolved();

        DgpsEngine e = anchored(100);
        assert pair(e, 101, 0, 0, 1) == null;
        assert pair(e, Double.NaN, 0, 0, 1) == null;
        assert e.processEpochPair(epoch(103, 0, sky(1)), epoch(104, 0, sky(1))) == null;
        e.predictImuLinearAccelEnu(Double.NaN, 0, 0, 0.02);
        e.predictImuLinearAccelEnu(0, 0, 0, Double.NaN);
        BaselineSolution stillValid = pair(e, 103, 0, 0, 1);
        assert stillValid.ambiguityFixedOrCalibrated && stillValid.tdcpUsedCount > 0;
        assertCold(pair(e, 104, 1, 0, 1));
        assertCold(pair(anchored(100), 103, 0, 1, 1));
        assertCold(pair(anchored(100), 108, 0, 0, 1));
        BaselineSolution lost = pair(anchored(100), 103, 0, 0, 1 | 4);
        assertCold(lost);
        assert lost.carrierLockedCount == 0;
        assert pair(anchored(604797), 0, 0, 0, 1).ambiguityFixedOrCalibrated : "GPS week wrap";

        // The high-elevation pivot loses both frequencies. Its new ADR clock reference
        // must agree with the retained states despite 20 m of common clock drift.
        e = anchored(100);
        List<SatObs> partial = sky(1);
        partial.removeIf(s -> s.svid == 1);
        BaselineSolution before = e.processEpochPair(epoch(103, 0, sky(1)), epoch(103.02, 0, partial));
        assert before.ambiguityFixedOrCalibrated && before.carrierLockedCount == 5;
        List<SatObs> movedClock = new ArrayList<>();
        for (SatObs s : sky(1)) {
            movedClock.add(new SatObs(1, s.svid, s.band, s.pseudorangeM+20, 1,
                    s.carrierPhaseM+20+(s.svid == 1 ? 7 : 0), .008, 1, 0, 44,
                    s.elevationDeg, s.azimuthDeg, false, 0, 0, 0));
        }
        BaselineSolution after = e.processEpochPair(epoch(104, 0, sky(1)), epoch(104.02, 0, movedClock));
        assert after.ambiguityFixedOrCalibrated && after.carrierLockedCount == 6;
        assert after.baselineLength3dM() < .001;

        e = new DgpsEngine();
        List<SatObs> repeated = sky(1);
        repeated.addAll(sky(1));
        repeated.add(obs(7, SignalBand.BDS_B1I, 30, 46, 1, 0)); // wrong constellation for its band
        repeated.add(obs(8, SignalBand.GPS_L1, 0, Double.NaN, 1, 0));
        repeated.add(obs(9, SignalBand.GPS_L1, 44, 43, 1, Double.NaN));
        repeated.add(obs(10, SignalBand.GPS_L1, Double.NaN, 50, 1, 0));
        BaselineSolution clean = e.processEpochPair(epoch(120, 0, repeated), epoch(120.02, 0, repeated));
        assert clean.commonSignalCount == 12 && clean.carrierLockedCount == 6 && clean.dualFreqUsedCount == 6;
        List<SatObs> single = sky(1);
        single.removeIf(s -> s.band != SignalBand.GPS_L5);
        BaselineSolution l5 = e.processEpochPair(epoch(121, 0, single), epoch(121.02, 0, single));
        assert l5.commonSignalCount == 6 && l5.dualFreqUsedCount == 0;

        List<SatObs> flat = new ArrayList<>();
        for (int i = 0; i < 6; i++) flat.add(obs(i+1, SignalBand.GPS_L1, 60*i, 40, 1, 0));
        assert e.processEpochPair(epoch(122, 0, flat), epoch(122.02, 0, flat)) == null;
        assert e.getJudge().getRecentWindowSnapshot().isEmpty() : "no stale ruler samples";
        assertCold(pair(e, 123, 0, 0, 1));
        List<SatObs> onlyThree = sky(1).subList(0, 6);
        assert e.processEpochPair(epoch(124, 0, onlyThree), epoch(124.02, 0, onlyThree)) == null;
        e.triggerKnownOriginCalibration(0, 0, 0);
        assertCold(pair(e, 125, 0, 0, 0));
        assert e.getCalibrationEpochsRemaining() == 0 : "code alone cannot calibrate phase";

        assert !PrecisionJudge.validCovariance(new double[][]{{1,2,0}, {2,1,0}, {0,0,1}});
        assert PrecisionJudge.classifyGrade(0.01, 10, 10, true, Double.NaN, 1) == PrecisionGrade.DEGRADED;
        assert PrecisionJudge.classifyEmpiricalR95(-0.01) == PrecisionGrade.DEGRADED;
        boolean caught = false;
        try { e.triggerKnownOriginCalibration(0, Double.NaN, 0); }
        catch (IllegalArgumentException expected) { caught = true; }
        assert caught;
        System.out.println("[PASS] GNSS integrity: epochs, clocks, ADR, geometry, duplicate bands, NaN, covariance");
    }
}
