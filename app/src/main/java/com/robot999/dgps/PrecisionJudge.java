package com.robot999.dgps;

import java.util.*;

/**
 * Real-time positioning accuracy judgment & field ground-truth validation engine.
 *
 * Combines:
 * 1. Posterior ENU covariance eigenvalue analysis (CEP50, R95/2DRMS, V95, 95% confidence ellipse)
 * 2. Empirical post-fit innovation variance factor (chi-square sigma_0 inflation against false optimism)
 * 3. Double-difference geometric dilution of precision (HDOP / VDOP / RDOP)
 * 4. Rolling static dispersion & Tape-Measure / Loop-Closure real-world ground-truth verifier
 */
public final class PrecisionJudge {

    /** Quantitative result of tape-measure or return-to-origin loop-closure verification. */
    public static final class GroundTruthEvaluation {
        public final int sampleCount;
        public final double trueDistanceM;
        public final double meanMeasuredDistanceM;
        public final double distanceBiasM;
        public final double rmse2dM;
        public final double rmse3dM;
        public final double cep50EmpiricalM;
        public final double r95EmpiricalM;
        public final double staticJitter2dM;
        public final RawGnssTypes.PrecisionGrade empiricalGrade;
        public final String reportZh;

        public GroundTruthEvaluation(
                int sampleCount, double trueDistanceM, double meanMeasuredDistanceM,
                double distanceBiasM, double rmse2dM, double rmse3dM,
                double cep50EmpiricalM, double r95EmpiricalM, double staticJitter2dM,
                RawGnssTypes.PrecisionGrade empiricalGrade, String reportZh) {
            this.sampleCount = sampleCount;
            this.trueDistanceM = trueDistanceM;
            this.meanMeasuredDistanceM = meanMeasuredDistanceM;
            this.distanceBiasM = distanceBiasM;
            this.rmse2dM = rmse2dM;
            this.rmse3dM = rmse3dM;
            this.cep50EmpiricalM = cep50EmpiricalM;
            this.r95EmpiricalM = r95EmpiricalM;
            this.staticJitter2dM = staticJitter2dM;
            this.empiricalGrade = empiricalGrade;
            this.reportZh = reportZh;
        }
    }

    private final Deque<double[]> recentEnuWindow = new ArrayDeque<>();
    private static final int MAX_WINDOW = 60;

    public void recordSolution(double eastM, double northM, double upM) {
        if (!Double.isFinite(eastM) || !Double.isFinite(northM) || !Double.isFinite(upM)) return;
        if (recentEnuWindow.size() >= MAX_WINDOW) recentEnuWindow.pollFirst();
        recentEnuWindow.addLast(new double[]{eastM, northM, upM});
    }

    public void clearWindow() {
        recentEnuWindow.clear();
    }

    /**
     * Compute formal & empirically-inflated accuracy metrics and grade for a single epoch solution.
     */
    public RawGnssTypes.BaselineSolution buildJudgedSolution(
            double gpsTowSec,
            double eastM, double northM, double upM,
            double velEastMps, double velNorthMps, double velUpMps,
            double[][] rawCov3x3,
            double[][] ddGeometryH,
            int commonSignalCount, int carrierLockedCount, int dualFreqUsedCount, int tdcpUsedCount,
            boolean ambiguityCalibratedOrFixed, double ambiguityRatio,
            double ageOfDiffSec, double postFitChi2, int dof) {

        // 1. Empirical variance-of-unit-weight inflation (protects against smartphone multipath overconfidence)
        double sigma0 = (dof > 0 && postFitChi2 > 0.0) ? Math.sqrt(postFitChi2 / dof) : 1.0;
        double inflation = Math.max(1.0, Math.min(sigma0, 6.0));
        if (ageOfDiffSec > 0.25) {
            // Inflate slightly when Base-Rover age of differential grows beyond 250 ms
            inflation *= (1.0 + 0.15 * (ageOfDiffSec - 0.25));
        }
        double scale2 = inflation * inflation;

        double[][] cov = new double[3][3];
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                cov[r][c] = rawCov3x3[r][c] * scale2;
            }
        }

        // 2. Eigenvalue decomposition of 2x2 horizontal covariance [P_EE, P_EN; P_EN, P_NN]
        double pEE = Math.max(1e-8, cov[0][0]);
        double pNN = Math.max(1e-8, cov[1][1]);
        double pEN = cov[0][1];
        double pUU = Math.max(1e-8, cov[2][2]);

        double diff = pEE - pNN;
        double disc = Math.sqrt(diff * diff + 4.0 * pEN * pEN);
        double lambdaMax = Math.max(1e-8, 0.5 * (pEE + pNN + disc));
        double lambdaMin = Math.max(1e-8, 0.5 * (pEE + pNN - disc));

        double sigmaMajor = Math.sqrt(lambdaMax);
        double sigmaMinor = Math.sqrt(lambdaMin);

        // Chi-square(2) 95% quantile = 5.99146 -> sqrt(5.99146) = 2.4477
        double semiMajor95 = 2.4477 * sigmaMajor;
        double semiMinor95 = 2.4477 * sigmaMinor;
        // 2DRMS (~95-98% horizontal radius) & accurate Bowditch/ Pitman CEP50 approximation
        double r95Horizontal = 2.0 * Math.sqrt(pEE + pNN);
        double cep50 = 0.5887 * (sigmaMajor + sigmaMinor);
        double v95Vertical = 1.96 * Math.sqrt(pUU);

        // Azimuth of major axis clockwise from North: atan2(v_E, v_N)
        double vecE = (Math.abs(pEN) > 1e-12) ? (lambdaMax - pNN) : (pEE >= pNN ? 1.0 : 0.0);
        double vecN = (Math.abs(pEN) > 1e-12) ? pEN : (pEE >= pNN ? 0.0 : 1.0);
        double azDeg = Math.toDegrees(Math.atan2(vecE, vecN));
        if (azDeg < 0) azDeg += 180.0;

        // 3. Relative DOPs from (H^T H)^-1
        double[] dops = computeRelativeDops(ddGeometryH);
        double hdop = dops[0], vdop = dops[1], rdop = dops[2];

        // 4. Five-tier engineering grade classification with strict sanity gates
        RawGnssTypes.PrecisionGrade grade = classifyGrade(
                r95Horizontal, commonSignalCount, carrierLockedCount,
                ambiguityCalibratedOrFixed, hdop, sigma0);

        recordSolution(eastM, northM, upM);
        double jitter2d = computeWindowJitter2d();

        String diag = String.format(Locale.US,
                "%s | R95=%.2fm CEP50=%.2fm V95=%.2fm | 共视%d(载波%d/双频%d/TDCP%d) | HDOP=%.1f σ0=%.2f 静稳=%.2fm",
                grade.titleZh, r95Horizontal, cep50, v95Vertical,
                commonSignalCount, carrierLockedCount, dualFreqUsedCount, tdcpUsedCount,
                hdop, sigma0, jitter2d);

        return new RawGnssTypes.BaselineSolution(
                gpsTowSec, eastM, northM, upM, velEastMps, velNorthMps, velUpMps,
                cov, commonSignalCount, carrierLockedCount, dualFreqUsedCount, tdcpUsedCount,
                ambiguityCalibratedOrFixed, ambiguityRatio, ageOfDiffSec, sigma0,
                hdop, vdop, rdop, cep50, r95Horizontal, v95Vertical,
                semiMajor95, semiMinor95, azDeg, grade, diag);
    }

    public static RawGnssTypes.PrecisionGrade classifyGrade(
            double r95HorizontalM, int commonSignals, int carrierLocked,
            boolean calibratedOrFixed, double hdop, double sigma0) {
        if (commonSignals < 4 || !Double.isFinite(r95HorizontalM) || r95HorizontalM > 2.50 || hdop > 8.0) {
            return RawGnssTypes.PrecisionGrade.DEGRADED;
        }
        if (r95HorizontalM <= 0.12 && carrierLocked >= 5 && calibratedOrFixed && sigma0 <= 2.2) {
            return RawGnssTypes.PrecisionGrade.CM_GRADE;
        }
        if (r95HorizontalM <= 0.35 && carrierLocked >= 4 && sigma0 <= 2.8) {
            return RawGnssTypes.PrecisionGrade.DM_HIGH;
        }
        if (r95HorizontalM <= 0.90 && carrierLocked >= 3) {
            return RawGnssTypes.PrecisionGrade.SUB_METER;
        }
        return RawGnssTypes.PrecisionGrade.METER_DGPS;
    }

    /** Compute horizontal dispersion (2D standard deviation) over recent rolling window. */
    public double computeWindowJitter2d() {
        int n = recentEnuWindow.size();
        if (n < 3) return 0.0;
        double sumE = 0, sumN = 0;
        for (double[] p : recentEnuWindow) {
            sumE += p[0];
            sumN += p[1];
        }
        double meanE = sumE / n;
        double meanN = sumN / n;
        double var = 0;
        for (double[] p : recentEnuWindow) {
            double de = p[0] - meanE;
            double dn = p[1] - meanN;
            var += de * de + dn * dn;
        }
        return Math.sqrt(var / (n - 1));
    }

    /**
     * Evaluate buffered trajectory against a known tape-measure baseline length (e.g. 2.00 m)
     * or known target coordinate (e.g. [0, 0, 0] return-to-origin loop closure).
     */
    public GroundTruthEvaluation evaluateTapeMeasureDistance(double trueHorizontalDistanceM) {
        List<double[]> pts = new ArrayList<>(recentEnuWindow);
        if (pts.isEmpty()) {
            return new GroundTruthEvaluation(0, trueHorizontalDistanceM, 0, 0, 0, 0, 0, 0, 0,
                    RawGnssTypes.PrecisionGrade.DEGRADED, "暂无观测样本");
        }
        int n = pts.size();
        double sumDist = 0, sqErr = 0;
        double[] absErrs = new double[n];
        for (int i = 0; i < n; i++) {
            double d = Math.hypot(pts.get(i)[0], pts.get(i)[1]);
            sumDist += d;
            double err = d - trueHorizontalDistanceM;
            sqErr += err * err;
            absErrs[i] = Math.abs(err);
        }
        Arrays.sort(absErrs);
        double meanDist = sumDist / n;
        double bias = meanDist - trueHorizontalDistanceM;
        double rmse = Math.sqrt(sqErr / n);
        double p50 = percentileSorted(absErrs, 0.50);
        double p95 = percentileSorted(absErrs, 0.95);
        double jitter = computeWindowJitter2d();
        RawGnssTypes.PrecisionGrade g = classifyEmpiricalR95(p95);

        String report = String.format(Locale.US,
                "实测核验(%d历元): 标尺=%.3fm 均值=%.3fm | 偏差=%+.1fcm RMSE=%.1fcm P50=%.1fcm P95=%.1fcm 抖动=%.1fcm -> %s",
                n, trueHorizontalDistanceM, meanDist,
                bias * 100.0, rmse * 100.0, p50 * 100.0, p95 * 100.0, jitter * 100.0, g.titleZh);
        return new GroundTruthEvaluation(n, trueHorizontalDistanceM, meanDist, bias, rmse, rmse, p50, p95, jitter, g, report);
    }

    /** Evaluate full 3D trajectory series against exact ground-truth ENU coordinates (used in benchmarks & loop closure). */
    public static GroundTruthEvaluation evaluateAgainstGroundTruthEnu(
            List<RawGnssTypes.BaselineSolution> solutions, List<double[]> trueEnu) {
        int n = Math.min(solutions.size(), trueEnu.size());
        if (n == 0) {
            return new GroundTruthEvaluation(0, 0, 0, 0, 0, 0, 0, 0, 0,
                    RawGnssTypes.PrecisionGrade.DEGRADED, "无样本");
        }
        double sumSq2d = 0, sumSq3d = 0, sumDistTrue = 0, sumDistEst = 0;
        double[] err2d = new double[n];
        for (int i = 0; i < n; i++) {
            RawGnssTypes.BaselineSolution s = solutions.get(i);
            double[] t = trueEnu.get(i);
            double de = s.eastM - t[0];
            double dn = s.northM - t[1];
            double du = s.upM - t[2];
            double e2 = Math.hypot(de, dn);
            err2d[i] = e2;
            sumSq2d += e2 * e2;
            sumSq3d += de * de + dn * dn + du * du;
            sumDistTrue += Math.hypot(t[0], t[1]);
            sumDistEst += Math.hypot(s.eastM, s.northM);
        }
        Arrays.sort(err2d);
        double rmse2d = Math.sqrt(sumSq2d / n);
        double rmse3d = Math.sqrt(sumSq3d / n);
        double cep50 = percentileSorted(err2d, 0.50);
        double r95 = percentileSorted(err2d, 0.95);
        double meanTrue = sumDistTrue / n;
        double meanEst = sumDistEst / n;
        RawGnssTypes.PrecisionGrade g = classifyEmpiricalR95(r95);

        String report = String.format(Locale.US,
                "真值评测(%d历元): 2D-RMSE=%.1fcm 3D-RMSE=%.1fcm | CEP50=%.1fcm R95=%.1fcm -> %s",
                n, rmse2d * 100.0, rmse3d * 100.0, cep50 * 100.0, r95 * 100.0, g.titleZh);
        return new GroundTruthEvaluation(n, meanTrue, meanEst, meanEst - meanTrue,
                rmse2d, rmse3d, cep50, r95, 0.0, g, report);
    }

    public static RawGnssTypes.PrecisionGrade classifyEmpiricalR95(double r95M) {
        if (r95M <= 0.12) return RawGnssTypes.PrecisionGrade.CM_GRADE;
        if (r95M <= 0.35) return RawGnssTypes.PrecisionGrade.DM_HIGH;
        if (r95M <= 0.90) return RawGnssTypes.PrecisionGrade.SUB_METER;
        if (r95M <= 2.50) return RawGnssTypes.PrecisionGrade.METER_DGPS;
        return RawGnssTypes.PrecisionGrade.DEGRADED;
    }

    private static double percentileSorted(double[] sorted, double q) {
        if (sorted.length == 0) return 0.0;
        double pos = q * (sorted.length - 1);
        int lo = (int) Math.floor(pos);
        int hi = Math.min(sorted.length - 1, lo + 1);
        double frac = pos - lo;
        return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
    }

    private static double[] computeRelativeDops(double[][] h) {
        if (h == null || h.length < 3) return new double[]{99.9, 99.9, 99.9};
        double[][] a = new double[3][3];
        for (double[] row : h) {
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) {
                    a[r][c] += row[r] * row[c];
                }
            }
        }
        double[][] inv = invert3x3(a);
        if (inv == null || inv[0][0] < 0 || inv[1][1] < 0 || inv[2][2] < 0) {
            return new double[]{99.9, 99.9, 99.9};
        }
        double hdop = Math.sqrt(inv[0][0] + inv[1][1]);
        double vdop = Math.sqrt(inv[2][2]);
        double rdop = Math.sqrt(inv[0][0] + inv[1][1] + inv[2][2]);
        return new double[]{hdop, vdop, rdop};
    }

    static double[][] invert3x3(double[][] m) {
        double a = m[0][0], b = m[0][1], c = m[0][2];
        double d = m[1][0], e = m[1][1], f = m[1][2];
        double g = m[2][0], h = m[2][1], i = m[2][2];
        double A = e * i - f * h;
        double B = -(d * i - f * g);
        double C = d * h - e * g;
        double det = a * A + b * B + c * C;
        if (!Double.isFinite(det) || Math.abs(det) < 1e-12) return null;
        double invDet = 1.0 / det;
        return new double[][]{
                {A * invDet, -(b * i - c * h) * invDet, (b * f - c * e) * invDet},
                {B * invDet, (a * i - c * g) * invDet, -(a * f - c * d) * invDet},
                {C * invDet, -(a * h - b * g) * invDet, (a * e - b * d) * invDet}
        };
    }
}
