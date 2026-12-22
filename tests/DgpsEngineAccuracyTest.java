package com.robot999.dgps;

import java.util.*;

/**
 * Automated physics-based verification & 4-scenario accuracy benchmark for 999ROBOT-Dual-Phone-DGPS.
 * Executed automatically with -ea assertions enabled during python -B build.py.
 */
public final class DgpsEngineAccuracyTest {

    private static final double REF_LAT = 39.9847;
    private static final double REF_LON = 116.3184;
    private static final double REF_ALT = 50.0;

    /** Simulated MEO satellite moving at orbital velocity around Earth. */
    private static final class SimSat {
        final int constellation;
        final int svid;
        final double az0Rad, el0Rad;
        final double azRateRadPerSec, elRateRadPerSec;
        final double range0M, radialVelMps;
        final double commonAtmoBiasM;       // Shared iono + tropo delay (cancels in DD, hurts single-phone SPP!)
        final double hwPhaseBiasL1M;        // Non-integer smartphone inter-receiver hardware phase bias!
        final double hwPhaseBiasL5M;
        final boolean dualFreqSupported;

        SimSat(int constellation, int svid, double azDeg, double elDeg,
               double azRateDegPerMin, double elRateDegPerMin,
               double range0M, double radialVelMps, double commonAtmoBiasM,
               double hwPhaseBiasL1M, double hwPhaseBiasL5M, boolean dualFreqSupported) {
            this.constellation = constellation;
            this.svid = svid;
            this.az0Rad = Math.toRadians(azDeg);
            this.el0Rad = Math.toRadians(elDeg);
            this.azRateRadPerSec = Math.toRadians(azRateDegPerMin) / 60.0;
            this.elRateRadPerSec = Math.toRadians(elRateDegPerMin) / 60.0;
            this.range0M = range0M;
            this.radialVelMps = radialVelMps;
            this.commonAtmoBiasM = commonAtmoBiasM;
            this.hwPhaseBiasL1M = hwPhaseBiasL1M;
            this.hwPhaseBiasL5M = hwPhaseBiasL5M;
            this.dualFreqSupported = dualFreqSupported;
        }

        double[] satEcefAt(double tSec, double[] baseEcef) {
            double az = az0Rad + azRateRadPerSec * tSec;
            double el = Math.max(Math.toRadians(18.0), Math.min(Math.toRadians(84.0), el0Rad + elRateRadPerSec * tSec));
            double r = range0M + radialVelMps * tSec;
            // Unit ENU vector -> rotate back to ECEF relative to baseEcef
            double eE = Math.cos(el) * Math.sin(az);
            double eN = Math.cos(el) * Math.cos(az);
            double eU = Math.sin(el);
            double lat = Math.toRadians(REF_LAT), lon = Math.toRadians(REF_LON);
            double sinLat = Math.sin(lat), cosLat = Math.cos(lat);
            double sinLon = Math.sin(lon), cosLon = Math.cos(lon);
            double dx = -sinLon * eE - sinLat * cosLon * eN + cosLat * cosLon * eU;
            double dy = cosLon * eE - sinLat * sinLon * eN + cosLat * sinLon * eU;
            double dz = cosLat * eN + sinLat * eU;
            return new double[]{baseEcef[0] + r * dx, baseEcef[1] + r * dy, baseEcef[2] + r * dz};
        }
    }

    private static double[] enuToEcef(double dE, double dN, double dU, double[] baseEcef) {
        double lat = Math.toRadians(REF_LAT), lon = Math.toRadians(REF_LON);
        double sinLat = Math.sin(lat), cosLat = Math.cos(lat);
        double sinLon = Math.sin(lon), cosLon = Math.cos(lon);
        double dx = -sinLon * dE - sinLat * cosLon * dN + cosLat * cosLon * dU;
        double dy = cosLon * dE - sinLat * sinLon * dN + cosLat * sinLon * dU;
        double dz = cosLat * dN + sinLat * dU;
        return new double[]{baseEcef[0] + dx, baseEcef[1] + dy, baseEcef[2] + dz};
    }

    private static List<SimSat> buildRealisticSkyConstellation(Random rng) {
        // 6 GPS + 5 BeiDou well-distributed sky geometry (elevations 22..78 deg)
        double[][] specs = {
                {RawGnssTypes.CONSTELLATION_GPS, 3,  25, 74,  0.4,  0.1, 20400e3, -180.0, 2.8, 1},
                {RawGnssTypes.CONSTELLATION_GPS, 8,  85, 52, -0.5,  0.3, 21500e3, +420.0, 3.6, 1},
                {RawGnssTypes.CONSTELLATION_GPS, 14, 155, 38,  0.6, -0.2, 22600e3, -540.0, 4.5, 1},
                {RawGnssTypes.CONSTELLATION_GPS, 21, 230, 61, -0.3,  0.2, 20900e3, +290.0, 3.1, 1},
                {RawGnssTypes.CONSTELLATION_GPS, 27, 305, 29,  0.5,  0.4, 23400e3, -630.0, 5.4, 1},
                {RawGnssTypes.CONSTELLATION_GPS, 30, 345, 44, -0.4, -0.2, 22100e3, +370.0, 3.9, 0},
                {RawGnssTypes.CONSTELLATION_BEIDOU, 6,  50, 68,  0.2,  0.1, 21800e3, -120.0, 2.9, 1},
                {RawGnssTypes.CONSTELLATION_BEIDOU, 11, 122, 47, -0.6,  0.3, 22300e3, +480.0, 3.8, 1},
                {RawGnssTypes.CONSTELLATION_BEIDOU, 19, 198, 56,  0.4, -0.3, 21200e3, -390.0, 3.3, 1},
                {RawGnssTypes.CONSTELLATION_BEIDOU, 25, 268, 35, -0.5,  0.3, 23100e3, +590.0, 4.8, 1},
                {RawGnssTypes.CONSTELLATION_BEIDOU, 33, 325, 24,  0.4,  0.2, 23900e3, -510.0, 5.9, 0},
        };
        List<SimSat> list = new ArrayList<>();
        for (double[] s : specs) {
            // Non-integer inter-smartphone phase biases (fractional cycles + integer ambiguities!)
            double biasL1 = (rng.nextInt(400) - 200) * 0.1903 + (rng.nextDouble() - 0.5) * 0.19;
            double biasL5 = (rng.nextInt(400) - 200) * 0.2548 + (rng.nextDouble() - 0.5) * 0.25;
            list.add(new SimSat((int) s[0], (int) s[1], s[2], s[3], s[4], s[5],
                    s[6], s[7], s[8], biasL1, biasL5, s[9] > 0.5));
        }
        return list;
    }

    private static RawGnssTypes.GnssEpoch synthesizePhoneEpoch(
            long seq, double towSec, double[] phoneEcef, double[] baseRefEcef,
            double rxClockBiasMeters, double rxClockDriftMps,
            List<SimSat> sats, Random rng, boolean isRover,
            boolean enableL5, Set<Integer> slipSvids, boolean injectMultipathSpikes) {

        List<RawGnssTypes.SatObs> obs = new ArrayList<>();
        for (SimSat sat : sats) {
            double dtOrb = (towSec % 50000.0);
            double[] satPos = sat.satEcefAt(dtOrb, baseRefEcef);
            double[] satPosNext = sat.satEcefAt(dtOrb + 0.01, baseRefEcef);

            double geomRange = dist3(satPos, phoneEcef);
            double geomRangeNext = dist3(satPosNext, phoneEcef);
            double radialRate = (geomRangeNext - geomRange) / 0.01;

            double[] enuDelta = BroadcastEphemeris.ecefDeltaToEnu(
                    satPos[0] - phoneEcef[0], satPos[1] - phoneEcef[1], satPos[2] - phoneEcef[2],
                    REF_LAT, REF_LON);
            double horiz = Math.hypot(enuDelta[0], enuDelta[1]);
            double elDeg = Math.toDegrees(Math.atan2(enuDelta[2], horiz));
            double azDeg = Math.toDegrees(Math.atan2(enuDelta[0], enuDelta[1]));
            if (azDeg < 0) azDeg += 360.0;

            double sinEl = Math.max(0.3, Math.sin(Math.toRadians(elDeg)));
            double cn0 = Math.min(46.0, 31.0 + 14.0 * sinEl + rng.nextGaussian() * 0.8);

            // Primary L1 / B1I signal
            RawGnssTypes.SignalBand primaryBand = (sat.constellation == RawGnssTypes.CONSTELLATION_BEIDOU)
                    ? RawGnssTypes.SignalBand.BDS_B1I
                    : RawGnssTypes.SignalBand.GPS_L1;

            double l1CodeSigma = 2.8 / sinEl;
            double l1PhaseSigma = 0.005 / sinEl;
            double spike = (injectMultipathSpikes && isRover && sat.svid == 27) ? 12.5 : 0.0;

            double pr1 = geomRange + rxClockBiasMeters + sat.commonAtmoBiasM / sinEl
                    + spike + rng.nextGaussian() * l1CodeSigma;
            double cp1 = geomRange + rxClockBiasMeters - sat.commonAtmoBiasM / sinEl
                    + (isRover ? sat.hwPhaseBiasL1M : 0.0) + rng.nextGaussian() * l1PhaseSigma;
            double dop1 = radialRate + rxClockDriftMps + rng.nextGaussian() * 0.03;

            boolean slipped = isRover && slipSvids != null && slipSvids.contains(sat.svid);
            int adrState = slipped
                    ? (RawGnssTypes.ADR_STATE_VALID | RawGnssTypes.ADR_STATE_CYCLE_SLIP)
                    : RawGnssTypes.ADR_STATE_VALID;
            if (slipped) cp1 += 7.0 * primaryBand.wavelengthM;

            obs.add(new RawGnssTypes.SatObs(
                    sat.constellation, sat.svid, primaryBand,
                    pr1, l1CodeSigma, cp1, l1PhaseSigma, adrState,
                    dop1, cn0, elDeg, azDeg, true, satPos[0], satPos[1], satPos[2]));

            // Secondary L5 / B2a wideband signal (3x lower code multipath!)
            if (enableL5 && sat.dualFreqSupported) {
                RawGnssTypes.SignalBand l5Band = (sat.constellation == RawGnssTypes.CONSTELLATION_BEIDOU)
                        ? RawGnssTypes.SignalBand.BDS_B2A
                        : RawGnssTypes.SignalBand.GPS_L5;
                double l5CodeSigma = 0.95 / sinEl;
                double l5PhaseSigma = 0.004 / sinEl;
                double pr5 = geomRange + rxClockBiasMeters + 1.79 * sat.commonAtmoBiasM / sinEl
                        + rng.nextGaussian() * l5CodeSigma;
                double cp5 = geomRange + rxClockBiasMeters - 1.79 * sat.commonAtmoBiasM / sinEl
                        + (isRover ? sat.hwPhaseBiasL5M : 0.0) + rng.nextGaussian() * l5PhaseSigma;
                obs.add(new RawGnssTypes.SatObs(
                        sat.constellation, sat.svid, l5Band,
                        pr5, l5CodeSigma, cp5, l5PhaseSigma, adrState,
                        dop1, Math.max(26.0, cn0 - 1.5), elDeg, azDeg,
                        true, satPos[0], satPos[1], satPos[2]));
            }
        }

        return new RawGnssTypes.GnssEpoch(seq, towSec, seq * 1_000_000_000L, 0,
                true, REF_LAT, REF_LON, REF_ALT, obs);
    }

    /** Single-Phone Standalone SPP solver (WLS on undifferenced L1+L5 pseudoranges) for fair baseline comparison! */
    private static double[] solveSinglePhoneSppEnu(RawGnssTypes.GnssEpoch epoch, double[] baseRefEcef) {
        double[] estEcef = baseRefEcef.clone();
        double clkBias = 0.0;
        for (int iter = 0; iter < 6; iter++) {
            double[][] hth = new double[4][4];
            double[] htz = new double[4];
            for (RawGnssTypes.SatObs s : epoch.observations) {
                double dx = s.satX - estEcef[0];
                double dy = s.satY - estEcef[1];
                double dz = s.satZ - estEcef[2];
                double r = Math.sqrt(dx * dx + dy * dy + dz * dz);
                double[] row = {-dx / r, -dy / r, -dz / r, 1.0};
                double resid = s.pseudorangeM - (r + clkBias);
                double w = 1.0 / (s.pseudorangeSigmaM * s.pseudorangeSigmaM);
                for (int a = 0; a < 4; a++) {
                    htz[a] += row[a] * w * resid;
                    for (int b = 0; b < 4; b++) hth[a][b] += row[a] * w * row[b];
                }
            }
            double[] delta = solveLinear4x4(hth, htz);
            if (delta == null) break;
            estEcef[0] += delta[0];
            estEcef[1] += delta[1];
            estEcef[2] += delta[2];
            clkBias += delta[3];
        }
        return BroadcastEphemeris.ecefDeltaToEnu(
                estEcef[0] - baseRefEcef[0], estEcef[1] - baseRefEcef[1], estEcef[2] - baseRefEcef[2],
                REF_LAT, REF_LON);
    }

    private static double[] solveLinear4x4(double[][] a, double[] b) {
        int n = 4;
        double[][] m = new double[n][n + 1];
        for (int i = 0; i < n; i++) {
            System.arraycopy(a[i], 0, m[i], 0, n);
            m[i][n] = b[i];
        }
        for (int col = 0; col < n; col++) {
            int piv = col;
            for (int r = col + 1; r < n; r++) {
                if (Math.abs(m[r][col]) > Math.abs(m[piv][col])) piv = r;
            }
            if (Math.abs(m[piv][col]) < 1e-12) return null;
            double[] tmp = m[col]; m[col] = m[piv]; m[piv] = tmp;
            double div = m[col][col];
            for (int j = col; j <= n; j++) m[col][j] /= div;
            for (int r = 0; r < n; r++) {
                if (r == col) continue;
                double f = m[r][col];
                for (int j = col; j <= n; j++) m[r][j] -= f * m[col][j];
            }
        }
        return new double[]{m[0][n], m[1][n], m[2][n], m[3][n]};
    }

    private static double dist3(double[] a, double[] b) {
        double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
        return Math.sqrt(dx * dx + dy * dy + dz * dz);
    }

    public static void main(String[] args) {
        System.out.println("=== 999ROBOT-Dual-Phone-DGPS Core Verification & Accuracy Judgment Suite ===");
        double[] baseEcef = BroadcastEphemeris.llaToEcef(REF_LAT, REF_LON, REF_ALT);
        Random rng = new Random(20261222L);
        List<SimSat> sats = buildRealisticSkyConstellation(rng);

        // 1. Binary UDP Codec & CRC32 Integrity Check
        RawGnssTypes.GnssEpoch sampleEpoch = synthesizePhoneEpoch(
                1L, 100100.0, baseEcef, baseEcef, 12500.0, 4.2, sats, rng, false, true, null, false);
        byte[] encoded = DgpsFrameCodec.encodeBinary(sampleEpoch);
        assert encoded.length < 1500 : "UDP differential frame must fit inside single Ethernet/Wi-Fi MTU (<1500B)";
        RawGnssTypes.GnssEpoch decoded = DgpsFrameCodec.decodeBinary(encoded, encoded.length);
        assert decoded != null && decoded.observations.size() == sampleEpoch.observations.size();
        encoded[25] ^= 0x40; // flip 1 bit -> CRC32 must reject
        assert DgpsFrameCodec.decodeBinary(encoded, encoded.length) == null : "CRC32 must reject corrupted UDP packet";
        System.out.printf(Locale.US, "[PASS] Binary UDP Differential Frame Codec (%d bytes/epoch for %d signals, CRC32 verified)%n",
                encoded.length, sampleEpoch.observations.size());

        // 2. Scenario A: 999ROBOT 3-Second Known-Origin Calibration + Figure-8 Kinematic Trajectory (35ms async skew!)
        DgpsEngine engineCalib = new DgpsEngine();
        DgpsEngine engineCodeOnly = new DgpsEngine();
        List<RawGnssTypes.BaselineSolution> calibSols = new ArrayList<>();
        List<RawGnssTypes.BaselineSolution> sppDiffSols = new ArrayList<>();
        List<RawGnssTypes.BaselineSolution> codeDgpsSols = new ArrayList<>();
        List<double[]> truthA = new ArrayList<>();

        engineCalib.triggerKnownOriginCalibration(0.0, 0.50, 0.0);

        for (int k = 0; k < 120; k++) {
            double tRover = 100100.0 + k * 1.0;
            double tBase = tRover - 0.035; // 35 ms asynchronous clock offset between Base & Rover phones!

            // First 3 seconds stationary at known origin [0, 0.50, 0], then 50m x 25m figure-8 robot loop
            double trueE, trueN, trueU = 0.0;
            if (k < 3) {
                trueE = 0.0;
                trueN = 0.50;
            } else {
                double tau = (k - 3) * 0.055;
                trueE = 25.0 * Math.sin(tau);
                trueN = 0.50 + 12.5 * Math.sin(2.0 * tau);
            }
            double[] roverEcef = enuToEcef(trueE, trueN, trueU, baseEcef);

            RawGnssTypes.GnssEpoch bEp = synthesizePhoneEpoch(
                    k + 1, tBase, baseEcef, baseEcef, 18400.0 + 3.1 * k, 3.1, sats, rng, false, true, null, false);
            RawGnssTypes.GnssEpoch rEp = synthesizePhoneEpoch(
                    k + 1, tRover, roverEcef, baseEcef, -9200.0 - 5.4 * k, -5.4, sats, rng, true, true, null, false);

            RawGnssTypes.BaselineSolution sol = engineCalib.processEpochPair(bEp, rEp);
            assert sol != null;

            // Compare against Single-Phone SPP relative to true Base LLA
            double[] sppEnu = solveSinglePhoneSppEnu(rEp, baseEcef);

            // Compare against Code-Only DGPS (strip carrier validity)
            List<RawGnssTypes.SatObs> codeOnlyObs = new ArrayList<>();
            for (RawGnssTypes.SatObs o : rEp.observations) {
                codeOnlyObs.add(new RawGnssTypes.SatObs(o.constellation, o.svid, o.band,
                        o.pseudorangeM, o.pseudorangeSigmaM, 0.0, 1.0, 0,
                        o.dopplerRangeRateMps, o.cn0DbHz, o.elevationDeg, o.azimuthDeg,
                        o.hasExactSatEcef, o.satX, o.satY, o.satZ));
            }
            engineCodeOnly.reset(); // single-epoch pure code WLS DGPS
            RawGnssTypes.BaselineSolution codeSol = engineCodeOnly.processEpochPair(bEp,
                    new RawGnssTypes.GnssEpoch(rEp.seq, rEp.gpsTowSec, rEp.elapsedRealtimeNanos, 0,
                            true, REF_LAT, REF_LON, REF_ALT, codeOnlyObs));

            if (k >= 3) {
                calibSols.add(sol);
                sppDiffSols.add(dummySol(sppEnu));
                codeDgpsSols.add(codeSol);
                truthA.add(new double[]{trueE, trueN, trueU});
            }
        }

        PrecisionJudge.GroundTruthEvaluation evSpp = PrecisionJudge.evaluateAgainstGroundTruthEnu(sppDiffSols, truthA);
        PrecisionJudge.GroundTruthEvaluation evCode = PrecisionJudge.evaluateAgainstGroundTruthEnu(codeDgpsSols, truthA);
        PrecisionJudge.GroundTruthEvaluation evCalib = PrecisionJudge.evaluateAgainstGroundTruthEnu(calibSols, truthA);

        System.out.println("  [Baseline 1 · 单手机无差分 SPP]        " + evSpp.reportZh);
        System.out.println("  [Baseline 2 · 双手机纯伪距差分 DGPS]    " + evCode.reportZh);
        System.out.println("  [Scenario A · 双频载波+TDCP+原点3s标定] " + evCalib.reportZh);

        assert evCalib.rmse2dM < 0.08 : "Calibrated Dual-Phone Carrier+TDCP 2D RMSE must be < 8 cm, got " + evCalib.rmse2dM;
        assert evCalib.r95EmpiricalM < 0.15 : "Calibrated Dual-Phone R95 must be < 15 cm, got " + evCalib.r95EmpiricalM;
        assert evCalib.rmse2dM < evSpp.rmse2dM * 0.03 : "Must improve over Single-Phone SPP by >30x";

        // 3. Scenario B: Cold-Start Uncalibrated Float Carrier-Phase + TDCP (no known origin!)
        DgpsEngine engineCold = new DgpsEngine();
        List<RawGnssTypes.BaselineSolution> coldPostConv = new ArrayList<>();
        List<double[]> truthB = new ArrayList<>();
        for (int k = 0; k < 150; k++) {
            double tRover = 200100.0 + k;
            double tBase = tRover - 0.022;
            double tau = k * 0.05;
            double trueE = 10.0 * Math.cos(tau);
            double trueN = 10.0 * Math.sin(tau);
            double[] roverEcef = enuToEcef(trueE, trueN, 0.0, baseEcef);

            RawGnssTypes.GnssEpoch bEp = synthesizePhoneEpoch(
                    k + 1, tBase, baseEcef, baseEcef, 5000.0 + 2.0 * k, 2.0, sats, rng, false, true, null, false);
            RawGnssTypes.GnssEpoch rEp = synthesizePhoneEpoch(
                    k + 1, tRover, roverEcef, baseEcef, -4000.0 - 1.5 * k, -1.5, sats, rng, true, true, null, false);
            RawGnssTypes.BaselineSolution sol = engineCold.processEpochPair(bEp, rEp);
            if (k >= 30) {
                coldPostConv.add(sol);
                truthB.add(new double[]{trueE, trueN, 0.0});
            }
        }
        PrecisionJudge.GroundTruthEvaluation evCold = PrecisionJudge.evaluateAgainstGroundTruthEnu(coldPostConv, truthB);
        System.out.println("  [Scenario B · 无标定冷启动浮点载波+TDCP] " + evCold.reportZh);
        assert evCold.rmse2dM < 0.45 : "Cold-start float carrier+TDCP post-30s 2D RMSE must be < 45 cm, got " + evCold.rmse2dM;

        // 4. Scenario C: Semi-Obstructed Courtyard (12.5m multipath spikes + mid-run cycle slips on 3 satellites)
        DgpsEngine engineUrban = new DgpsEngine();
        engineUrban.triggerKnownOriginCalibration(2.0, -1.0, 0.0);
        List<RawGnssTypes.BaselineSolution> urbanSols = new ArrayList<>();
        List<double[]> truthC = new ArrayList<>();
        for (int k = 0; k < 90; k++) {
            double tRover = 300100.0 + k;
            double trueE = (k < 3) ? 2.0 : (2.0 + 0.35 * (k - 3));
            double trueN = (k < 3) ? -1.0 : (-1.0 + 0.20 * (k - 3));
            double[] roverEcef = enuToEcef(trueE, trueN, 0.0, baseEcef);

            Set<Integer> slips = (k == 35 || k == 60) ? new HashSet<>(Arrays.asList(8, 14, 25)) : null;
            boolean spike = (k >= 20 && k <= 50);

            RawGnssTypes.GnssEpoch bEp = synthesizePhoneEpoch(
                    k + 1, tRover - 0.015, baseEcef, baseEcef, 1000.0, 1.0, sats, rng, false, true, null, false);
            RawGnssTypes.GnssEpoch rEp = synthesizePhoneEpoch(
                    k + 1, tRover, roverEcef, baseEcef, -2000.0, -1.0, sats, rng, true, true, slips, spike);
            RawGnssTypes.BaselineSolution sol = engineUrban.processEpochPair(bEp, rEp);
            if (k >= 3) {
                urbanSols.add(sol);
                truthC.add(new double[]{trueE, trueN, 0.0});
            }
        }
        PrecisionJudge.GroundTruthEvaluation evUrban = PrecisionJudge.evaluateAgainstGroundTruthEnu(urbanSols, truthC);
        System.out.println("  [Scenario C · 庭院12.5m多路径反射+周跳] " + evUrban.reportZh);
        assert evUrban.r95EmpiricalM < 0.30 : "Robust Huber + slip handling must hold R95 < 30 cm, got " + evUrban.r95EmpiricalM;

        // 5a. Scenario D1: Uncalibrated Cold-Start Static 2.000m Ruler Test (CRLB ~ 206cm / sqrt(52) = 28.6cm)
        DgpsEngine engineTapeCold = new DgpsEngine();
        engineTapeCold.setStaticRoverTestMode(true);
        double[] tapeRoverEcef = enuToEcef(1.200, 1.600, 0.0, baseEcef); // exact 2.000 m horizontal distance!
        for (int k = 0; k < 75; k++) {
            if (k == 30) engineTapeCold.getJudge().clearWindow();
            double t = 400100.0 + k;
            RawGnssTypes.GnssEpoch bEp = synthesizePhoneEpoch(
                    k + 1, t, baseEcef, baseEcef, 3000.0, 0.5, sats, rng, false, true, null, false);
            RawGnssTypes.GnssEpoch rEp = synthesizePhoneEpoch(
                    k + 1, t + 0.010, tapeRoverEcef, baseEcef, -3000.0, -0.5, sats, rng, true, true, null, false);
            engineTapeCold.processEpochPair(bEp, rEp);
        }
        PrecisionJudge.GroundTruthEvaluation evTapeCold = engineTapeCold.getJudge().evaluateTapeMeasureDistance(2.000);
        System.out.println("  [Scenario D1 · 无标定冷启 2.000m 卷尺核验] " + evTapeCold.reportZh);
        assert Math.abs(evTapeCold.distanceBiasM) < 0.45 && evTapeCold.staticJitter2dM < 0.12
                : "Unexpected cold static ruler error: " + evTapeCold.reportZh;

        // 5b. Scenario D2: 3s Origin Calibration at [0,0,0] -> Move Rover to 2.000m Mark on Tape Measure!
        DgpsEngine engineTapeCalib = new DgpsEngine();
        engineTapeCalib.triggerKnownOriginCalibration(0.0, 0.0, 0.0);
        for (int k = 0; k < 45; k++) {
            if (k == 15) engineTapeCalib.getJudge().clearWindow();
            double t = 410100.0 + k;
            double frac = (k < 3) ? 0.0 : Math.min(1.0, (k - 3) / 10.0);
            double[] rPos = enuToEcef(1.200 * frac, 1.600 * frac, 0.0, baseEcef);
            RawGnssTypes.GnssEpoch bEp = synthesizePhoneEpoch(
                    k + 1, t, baseEcef, baseEcef, 4200.0, 0.8, sats, rng, false, true, null, false);
            RawGnssTypes.GnssEpoch rEp = synthesizePhoneEpoch(
                    k + 1, t + 0.012, rPos, baseEcef, -2100.0, -0.6, sats, rng, true, true, null, false);
            engineTapeCalib.processEpochPair(bEp, rEp);
        }
        PrecisionJudge.GroundTruthEvaluation evTapeCalib = engineTapeCalib.getJudge().evaluateTapeMeasureDistance(2.000);
        System.out.println("  [Scenario D2 · 原点标定后推至2.000m卷尺核验] " + evTapeCalib.reportZh);
        assert Math.abs(evTapeCalib.distanceBiasM) < 0.03 && evTapeCalib.r95EmpiricalM < 0.04
                : "Expected cm-level calibrated tape-measure accuracy, got: " + evTapeCalib.reportZh;

        // 6. Scenario E: 3-Minute O -> A (2.000m) -> B -> O Rapid Accuracy Protocol End-to-End Test!
        DgpsEngine engineRapid = new DgpsEngine();
        engineRapid.triggerKnownOriginCalibration(0.0, 0.50, 0.0);
        PrecisionJudge.RapidAccuracySession rapid = engineRapid.getJudge().getRapidSession();
        // Step 1: 12s stationary at O (0.0, 0.50)
        for (int k = 0; k < 12; k++) {
            double t = 420100.0 + k;
            double[] rPos = enuToEcef(0.0, 0.50, 0.0, baseEcef);
            engineRapid.processEpochPair(
                    synthesizePhoneEpoch(k + 1, t, baseEcef, baseEcef, 1500.0, 0.3, sats, rng, false, true, null, false),
                    synthesizePhoneEpoch(k + 1, t + 0.015, rPos, baseEcef, -1800.0, -0.4, sats, rng, true, true, null, false));
        }
        String step1Msg = rapid.captureStep1Origin(engineRapid.getJudge().getRecentWindowSnapshot());
        // Step 2: Move to A rotated 37 deg off-North at exact 2.000m chord from O!
        double thetaRad = Math.toRadians(37.0);
        double aE = 2.000 * Math.sin(thetaRad), aN = 0.50 + 2.000 * Math.cos(thetaRad);
        for (int k = 12; k < 28; k++) {
            double t = 420100.0 + k;
            double alpha = Math.min(1.0, (k - 11) / 6.0);
            double[] rPos = enuToEcef(aE * alpha, 0.50 + (aN - 0.50) * alpha, 0.0, baseEcef);
            engineRapid.processEpochPair(
                    synthesizePhoneEpoch(k + 1, t, baseEcef, baseEcef, 1500.0, 0.3, sats, rng, false, true, null, false),
                    synthesizePhoneEpoch(k + 1, t + 0.015, rPos, baseEcef, -1800.0, -0.4, sats, rng, true, true, null, false));
        }
        String step2Msg = rapid.captureStep2TapePointA(engineRapid.getJudge().getRecentWindowSnapshot(), 2.000);
        // Step 3: Drive out via waypoint B (-4.0m, 5.5m) and return to exact starting cross O (0.0, 0.50)!
        for (int k = 28; k < 56; k++) {
            double t = 420100.0 + k;
            double curE, curN;
            if (k < 38) {
                double u = (k - 27) / 10.0;
                curE = aE + (-4.0 - aE) * u;
                curN = aN + (5.5 - aN) * u;
            } else if (k < 48) {
                double u = (k - 37) / 10.0;
                curE = -4.0 * (1.0 - u);
                curN = 5.5 + (0.50 - 5.5) * u;
            } else {
                curE = 0.0;
                curN = 0.50;
            }
            double[] rPos = enuToEcef(curE, curN, 0.0, baseEcef);
            engineRapid.processEpochPair(
                    synthesizePhoneEpoch(k + 1, t, baseEcef, baseEcef, 1500.0, 0.3, sats, rng, false, true, null, false),
                    synthesizePhoneEpoch(k + 1, t + 0.015, rPos, baseEcef, -1800.0, -0.4, sats, rng, true, true, null, false));
        }
        PrecisionJudge.RapidTestReport rapidRep = rapid.captureStep3LoopClosureAtOrigin(engineRapid.getJudge().getRecentWindowSnapshot());
        System.out.println("  [Scenario E · 3分钟 O-A-B 快速测精法] " + step1Msg + " | " + step2Msg);
        System.out.println("    -> 闭环归零=" + String.format(Locale.US, "%.1fcm", rapidRep.loopClosureError2dM * 100.0)
                + " 弦长误差=" + String.format(Locale.US, "%.1fcm", rapidRep.chordAbsErrorM * 100.0)
                + " 总评=" + rapidRep.overallGrade.titleZh);
        assert rapidRep.chordAbsErrorM < 0.03 && rapidRep.loopClosureError2dM < 0.03
                : "Rapid O-A-B protocol failed cm-level check: " + rapidRep.summaryZh;

        System.out.println("=== ALL DGPS SOLVER & PRECISION JUDGMENT ASSERTIONS PASSED ===");
    }

    private static RawGnssTypes.BaselineSolution dummySol(double[] enu) {
        return new RawGnssTypes.BaselineSolution(
                0, enu[0], enu[1], enu[2], 0, 0, 0, new double[3][3],
                0, 0, 0, 0, false, 1.0, 0, 1.0, 1, 1, 1, 0, 0, 0, 0, 0, 0,
                RawGnssTypes.PrecisionGrade.DEGRADED, "");
    }
}
