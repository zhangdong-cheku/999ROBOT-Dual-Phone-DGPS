package com.robot999.dgps;

import java.util.*;

/**
 * Pure-Java data structures for Android 10+ Raw GNSS observations, relative ENU baselines,
 * hardware diagnostics, and real-time positioning accuracy judgments.
 */
public final class RawGnssTypes {
    private RawGnssTypes() {}

    public static final double SPEED_OF_LIGHT = 299_792_458.0;
    public static final long NANOS_PER_WEEK = 604_800L * 1_000_000_000L;
    public static final long NANOS_PER_DAY = 86_400L * 1_000_000_000L;
    public static final long BDS_TO_GPS_LEAP_NANOS = 14L * 1_000_000_000L;

    // Android GnssStatus constellation constants (mirrored so pure-Java tests need no android.jar)
    public static final int CONSTELLATION_UNKNOWN = 0;
    public static final int CONSTELLATION_GPS = 1;
    public static final int CONSTELLATION_SBAS = 2;
    public static final int CONSTELLATION_GLONASS = 3;
    public static final int CONSTELLATION_QZSS = 4;
    public static final int CONSTELLATION_BEIDOU = 5;
    public static final int CONSTELLATION_GALILEO = 6;

    // Android GnssMeasurement ADR state bitmasks
    public static final int ADR_STATE_VALID = 1;
    public static final int ADR_STATE_RESET = 1 << 1;
    public static final int ADR_STATE_CYCLE_SLIP = 1 << 2;
    public static final int ADR_STATE_HALF_CYCLE_RESOLVED = 1 << 3;
    public static final int ADR_STATE_HALF_CYCLE_REPORTED = 1 << 4;

    // Android GnssMeasurement tracking state bitmasks
    public static final int STATE_CODE_LOCK = 1;
    public static final int STATE_TOW_DECODED = 1 << 3;
    public static final int STATE_TOW_KNOWN = 1 << 14;
    public static final int STATE_GLO_TOD_DECODED = 1 << 7;
    public static final int STATE_GLO_TOD_KNOWN = 1 << 15;

    /** Canonical frequency band identifier for grouping double-difference observations. */
    public enum SignalBand {
        GPS_L1(CONSTELLATION_GPS, 1575.42e6, false, "G-L1"),
        GPS_L5(CONSTELLATION_GPS, 1176.45e6, true, "G-L5"),
        BDS_B1I(CONSTELLATION_BEIDOU, 1561.098e6, false, "C-B1I"),
        BDS_B1C(CONSTELLATION_BEIDOU, 1575.42e6, false, "C-B1C"),
        BDS_B2A(CONSTELLATION_BEIDOU, 1176.45e6, true, "C-B2a"),
        GAL_E1(CONSTELLATION_GALILEO, 1575.42e6, false, "E-E1"),
        GAL_E5A(CONSTELLATION_GALILEO, 1176.45e6, true, "E-E5a"),
        QZS_L1(CONSTELLATION_QZSS, 1575.42e6, false, "J-L1"),
        QZS_L5(CONSTELLATION_QZSS, 1176.45e6, true, "J-L5");

        public final int constellation;
        public final double frequencyHz;
        public final double wavelengthM;
        public final boolean widebandLowMultipath;
        public final String label;

        SignalBand(int constellation, double frequencyHz, boolean widebandLowMultipath, String label) {
            this.constellation = constellation;
            this.frequencyHz = frequencyHz;
            this.wavelengthM = SPEED_OF_LIGHT / frequencyHz;
            this.widebandLowMultipath = widebandLowMultipath;
            this.label = label;
        }

        public static SignalBand classify(int constellation, double carrierFreqHz) {
            // Do not alias L2 to L1, E5b to E5a, or an unknown channel to a valid wavelength.
            for (SignalBand band : values()) {
                if (band.constellation == constellation && Math.abs(carrierFreqHz - band.frequencyHz) < 1e6) {
                    return band;
                }
            }
            return null;
        }
    }

    /** Five-level engineering accuracy grade judged in real time. */
    public enum PrecisionGrade {
        CM_GRADE(5, "厘米级高精解 (CM)", 0xFF00776C),
        DM_HIGH(4, "分米级载波解 (DM)", 0xFF0F766E),
        SUB_METER(3, "亚米级平滑解 (Sub-m)", 0xFF2563EB),
        METER_DGPS(2, "米级伪距差分 (DGPS)", 0xFFD97706),
        DEGRADED(1, "粗略/收敛中 (Coarse)", 0xFFCF3846);

        public final int level;
        public final String titleZh;
        public final int badgeColor;

        PrecisionGrade(int level, String titleZh, int badgeColor) {
            this.level = level;
            this.titleZh = titleZh;
            this.badgeColor = badgeColor;
        }
    }

    /** Single satellite-frequency raw measurement within one epoch. */
    public static final class SatObs {
        public final int constellation;
        public final int svid;
        public final SignalBand band;
        public final double pseudorangeM;
        public final double pseudorangeSigmaM;
        public final double carrierPhaseM;       // AccumulatedDeltaRangeMeters
        public final double carrierSigmaM;
        public final int adrState;
        public final double dopplerRangeRateMps; // NaN means unavailable for time extrapolation.
        public final double cn0DbHz;
        public final double elevationDeg;
        public final double azimuthDeg;
        // Optional exact ECEF satellite coordinates (when Keplerian ephemeris is available)
        public final boolean hasExactSatEcef;
        public final double satX, satY, satZ;

        public SatObs(
                int constellation, int svid, SignalBand band,
                double pseudorangeM, double pseudorangeSigmaM,
                double carrierPhaseM, double carrierSigmaM, int adrState,
                double dopplerRangeRateMps, double cn0DbHz,
                double elevationDeg, double azimuthDeg,
                boolean hasExactSatEcef, double satX, double satY, double satZ) {
            this.constellation = constellation;
            this.svid = svid;
            this.band = band;
            this.pseudorangeM = pseudorangeM;
            this.pseudorangeSigmaM = pseudorangeSigmaM;
            this.carrierPhaseM = carrierPhaseM;
            this.carrierSigmaM = carrierSigmaM;
            this.adrState = adrState;
            this.dopplerRangeRateMps = dopplerRangeRateMps;
            this.cn0DbHz = cn0DbHz;
            this.elevationDeg = elevationDeg;
            this.azimuthDeg = azimuthDeg;
            this.hasExactSatEcef = hasExactSatEcef;
            this.satX = satX;
            this.satY = satY;
            this.satZ = satZ;
        }

        public String key() {
            return band.label + ":" + svid;
        }

        /** v1 frames carry only the rate. Mark unreliable phone rates before serialization. */
        static final double MAX_RATE_SIGMA_MPS = 0.5;

        static double checkedRateMps(double rateMps, double sigmaMps) {
            return Math.abs(rateMps) < 10000 && sigmaMps > 0 && sigmaMps <= MAX_RATE_SIGMA_MPS
                    ? rateMps : Double.NaN;
        }

        public boolean isCarrierContinuous() {
            return (adrState & ADR_STATE_VALID) != 0
                    && (adrState & (ADR_STATE_RESET | ADR_STATE_CYCLE_SLIP)) == 0
                    && ((adrState & ADR_STATE_HALF_CYCLE_REPORTED) == 0 || isHalfCycleResolved())
                    && carrierSigmaM > 0 && carrierSigmaM < 0.2
                    && Math.abs(carrierPhaseM) > 1e-6 && Math.abs(carrierPhaseM) < 1e10;
        }

        public boolean isHalfCycleResolved() {
            int mask = ADR_STATE_HALF_CYCLE_REPORTED | ADR_STATE_HALF_CYCLE_RESOLVED;
            return (adrState & mask) == mask;
        }
    }

    /** Complete 1 Hz GNSS epoch captured on either Base Phone or Rover Phone. */
    public static final class GnssEpoch {
        public final long seq;
        public final double gpsTowSec;           // Receiver time in GPS Time-of-Week seconds
        public final long elapsedRealtimeNanos;  // Android 10+ monotonic timestamp
        public final int clockDiscontinuityCount;
        public final boolean hasApproxWgs84;
        public final double approxLatDeg, approxLonDeg, approxAltM;
        public final List<SatObs> observations;

        public GnssEpoch(
                long seq, double gpsTowSec, long elapsedRealtimeNanos, int clockDiscontinuityCount,
                boolean hasApproxWgs84, double approxLatDeg, double approxLonDeg, double approxAltM,
                List<SatObs> observations) {
            this.seq = seq;
            this.gpsTowSec = gpsTowSec;
            this.elapsedRealtimeNanos = elapsedRealtimeNanos;
            this.clockDiscontinuityCount = clockDiscontinuityCount;
            this.hasApproxWgs84 = hasApproxWgs84;
            this.approxLatDeg = approxLatDeg;
            this.approxLonDeg = approxLonDeg;
            this.approxAltM = approxAltM;
            this.observations = Collections.unmodifiableList(new ArrayList<>(observations));
        }
    }

    /** Smartphone GNSS hardware capability audit report (Android 10+). */
    public static final class HardwareCapabilityReport {
        public final int sdkInt;
        public final boolean supportsRawMeasurements;
        public final boolean supportsFullTrackingApi;
        public final boolean hasDualFrequencyL5OrB2a;
        public final boolean hasContinuousCarrierPhase;
        public final boolean hasNavigationMessages;
        public final int trackedSatCount;
        public final int dualFreqSignalCount;
        public final int validCarrierCount;
        public final int cycleSlipCount;
        public final double meanTop4Cn0DbHz;
        public final String summaryZh;

        public HardwareCapabilityReport(
                int sdkInt, boolean supportsRawMeasurements, boolean supportsFullTrackingApi,
                boolean hasDualFrequencyL5OrB2a, boolean hasContinuousCarrierPhase,
                boolean hasNavigationMessages, int trackedSatCount, int dualFreqSignalCount,
                int validCarrierCount, int cycleSlipCount, double meanTop4Cn0DbHz, String summaryZh) {
            this.sdkInt = sdkInt;
            this.supportsRawMeasurements = supportsRawMeasurements;
            this.supportsFullTrackingApi = supportsFullTrackingApi;
            this.hasDualFrequencyL5OrB2a = hasDualFrequencyL5OrB2a;
            this.hasContinuousCarrierPhase = hasContinuousCarrierPhase;
            this.hasNavigationMessages = hasNavigationMessages;
            this.trackedSatCount = trackedSatCount;
            this.dualFreqSignalCount = dualFreqSignalCount;
            this.validCarrierCount = validCarrierCount;
            this.cycleSlipCount = cycleSlipCount;
            this.meanTop4Cn0DbHz = meanTop4Cn0DbHz;
            this.summaryZh = summaryZh;
        }
    }

    /** Output of one Dual-Phone DGPS solver step + real-time accuracy judgment. */
    public static final class BaselineSolution {
        public final double gpsTowSec;
        public final double eastM, northM, upM;
        public final double velEastMps, velNorthMps, velUpMps;
        public final double[][] covEnu;          // 3x3 posterior covariance (inflated by post-fit chi2)
        public final int commonSignalCount;
        public final int carrierLockedCount;    // distinct (constellation, satellite) with a carrier DD
        public final int dualFreqUsedCount;     // distinct satellites with both primary and L5-class DD
        public final int tdcpUsedCount;
        public final boolean ambiguityFixedOrCalibrated;
        public final double ambiguityRatio;
        public final double ageOfDiffSec;        // |t_rover - t_base|
        public final double unitWeightSigma0;    // sqrt(v^T R^-1 v / dof)
        public final double hdop, vdop, rdop;
        public final double cep50M;              // 50% circular error probable (horizontal)
        public final double r95HorizontalM;      // 95% horizontal confidence radius (~2DRMS)
        public final double v95VerticalM;        // 95% vertical confidence half-width (1.96 * sigma_U)
        public final double semiMajor95M;        // 95% error ellipse major semi-axis
        public final double semiMinor95M;        // 95% error ellipse minor semi-axis
        public final double ellipseAzimuthDeg;   // Orientation of major axis (deg clockwise from North)
        public final PrecisionGrade grade;
        public final String diagnosticZh;

        public BaselineSolution(
                double gpsTowSec,
                double eastM, double northM, double upM,
                double velEastMps, double velNorthMps, double velUpMps,
                double[][] covEnu,
                int commonSignalCount, int carrierLockedCount, int dualFreqUsedCount, int tdcpUsedCount,
                boolean ambiguityFixedOrCalibrated, double ambiguityRatio,
                double ageOfDiffSec, double unitWeightSigma0,
                double hdop, double vdop, double rdop,
                double cep50M, double r95HorizontalM, double v95VerticalM,
                double semiMajor95M, double semiMinor95M, double ellipseAzimuthDeg,
                PrecisionGrade grade, String diagnosticZh) {
            this.gpsTowSec = gpsTowSec;
            this.eastM = eastM;
            this.northM = northM;
            this.upM = upM;
            this.velEastMps = velEastMps;
            this.velNorthMps = velNorthMps;
            this.velUpMps = velUpMps;
            this.covEnu = covEnu;
            this.commonSignalCount = commonSignalCount;
            this.carrierLockedCount = carrierLockedCount;
            this.dualFreqUsedCount = dualFreqUsedCount;
            this.tdcpUsedCount = tdcpUsedCount;
            this.ambiguityFixedOrCalibrated = ambiguityFixedOrCalibrated;
            this.ambiguityRatio = ambiguityRatio;
            this.ageOfDiffSec = ageOfDiffSec;
            this.unitWeightSigma0 = unitWeightSigma0;
            this.hdop = hdop;
            this.vdop = vdop;
            this.rdop = rdop;
            this.cep50M = cep50M;
            this.r95HorizontalM = r95HorizontalM;
            this.v95VerticalM = v95VerticalM;
            this.semiMajor95M = semiMajor95M;
            this.semiMinor95M = semiMinor95M;
            this.ellipseAzimuthDeg = ellipseAzimuthDeg;
            this.grade = grade;
            this.diagnosticZh = diagnosticZh;
        }

        public double horizontalDistanceM() {
            return Math.hypot(eastM, northM);
        }

        public double baselineLength3dM() {
            return Math.sqrt(eastM * eastM + northM * northM + upM * upM);
        }
    }
}
