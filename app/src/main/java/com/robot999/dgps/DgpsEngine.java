package com.robot999.dgps;

import java.util.*;

/**
 * Dual-Smartphone Raw GNSS High-Precision Positioning Engine (Android 10+).
 *
 * Architecture:
 * 1. Asynchronous Base-to-Rover Doppler range-rate time alignment with age-dependent variance
 * 2. Multi-constellation, multi-frequency (GPS L1/L5, BDS B1I/B1C/B2a, GAL E1/E5a) Double-Differencing
 * 3. Time-Differenced Carrier Phase (TDCP) velocity & relative displacement constraint (ambiguity-free!)
 * 4. Tightly-coupled Extended Kalman Filter storing [dE, dN, dU, vE, vN, vU, B_1 ... B_M] where B_s are
 *    per-signal single-difference float phase biases (seamless pivot satellite handover with zero resets!)
 * 5. 999ROBOT Known-Origin 3-Second Fast Ambiguity Calibration (via visual origin tag / charging dock)
 * 6. Huber / 3.5-sigma innovation outlier gating + PrecisionJudge empirical variance-factor evaluation
 */
public final class DgpsEngine {

    private static final double MIN_ELEVATION_DEG = 15.0;
    private static final double MIN_CN0_DBHZ = 22.0;
    private static final double MAX_DIFF_AGE_SEC = 0.65;
    private static final double MAX_CONTINUITY_SEC = 2.5;

    // Use ECEF only after one receiver supplies a valid geographic reference.
    private double refLatDeg, refLonDeg, refAltM;
    private boolean hasRefLla = false;

    // Core 6-DOF kinematic state [E, N, U, vE, vN, vU] + dynamic per-signal SD phase bias states B_s
    private boolean initialized = false;
    private double lastTowSec = Double.NaN;
    private double lastBaseTowSec = Double.NaN;
    private int lastBaseClock, lastRoverClock;
    private double imuPredictionSec;
    private final List<String> biasKeys = new ArrayList<>(); // index i -> state index (6 + i)
    private double[] x = new double[6];
    private double[][] P = new double[6][6];

    // Previous synchronized observations for ambiguity-free TDCP delta-position constraint
    private double prevSyncTowSec = Double.NaN;
    private double[] prevPosEnu = null;
    private final Map<String, Double> prevSingleDiffCarrier = new HashMap<>(); // SD + previous LOS dot previous position
    private final Map<String, MatchedPair> previousSignals = new HashMap<>();

    // Known-origin calibration status (e.g. 999ROBOT starting dock / visual origin marker)
    private boolean knownBaselineCalibrated = false;
    private double pendingCalibE, pendingCalibN, pendingCalibU;
    private int pendingCalibEpochsRemaining = 0;

    // High-rate IMU / wheel velocity propagation accumulator between 1 Hz GNSS updates
    private double kinematicAccelSigmaMps2 = 0.85; // suitable for 999ROBOT mobile robot (0 ~ 1.5 m/s)
    private boolean staticBaseMode = false;        // optional static rover test mode

    private final PrecisionJudge judge = new PrecisionJudge();

    public PrecisionJudge getJudge() {
        return judge;
    }

    public void setStaticRoverTestMode(boolean staticRover) {
        this.staticBaseMode = staticRover;
        this.kinematicAccelSigmaMps2 = staticRover ? 0.03 : 0.85;
    }

    public void reset() {
        initialized = false;
        imuPredictionSec = 0.0;
        hasRefLla = false;
        lastTowSec = Double.NaN;
        lastBaseTowSec = Double.NaN;
        biasKeys.clear();
        x = new double[6];
        P = new double[6][6];
        prevSyncTowSec = Double.NaN;
        prevPosEnu = null;
        prevSingleDiffCarrier.clear();
        previousSignals.clear();
        knownBaselineCalibrated = false;
        pendingCalibEpochsRemaining = 0;
        judge.clearWindow();
        judge.getRapidSession().reset();
    }

    /**
     * Trigger 999ROBOT 3-second Known-Origin Fast Ambiguity Calibration!
     * Example: Base Phone is mounted at dock [0, 0, 0] and Rover starts at [0.0, 0.50, 0.85] m.
     */
    public void triggerKnownOriginCalibration(double knownEastM, double knownNorthM, double knownUpM) {
        if (!(Math.hypot(Math.hypot(knownEastM, knownNorthM), knownUpM) <= 10000)) {
            throw new IllegalArgumentException("已知基线须为 10 km 以内的有限 ENU 坐标");
        }
        reset(); // a new origin invalidates all existing carrier biases and accuracy samples
        this.pendingCalibE = knownEastM;
        this.pendingCalibN = knownNorthM;
        this.pendingCalibU = knownUpM;
        this.pendingCalibEpochsRemaining = 3;
    }

    public int getCalibrationEpochsRemaining() {
        return pendingCalibEpochsRemaining;
    }

    /** Optional 50-100 Hz Android IMU linear-acceleration dead-reckoning step between GNSS epochs. */
    public void predictImuLinearAccelEnu(double axEast, double ayNorth, double azUp, double dtSec) {
        if (!initialized || staticBaseMode || !(dtSec > 0 && dtSec <= 0.25)
                || !(Math.hypot(Math.hypot(axEast, ayNorth), azUp) <= 30)
                || imuPredictionSec + dtSec > MAX_CONTINUITY_SEC) return;
        imuPredictionSec += dtSec;
        x[0] += x[3] * dtSec + 0.5 * axEast * dtSec * dtSec;
        x[1] += x[4] * dtSec + 0.5 * ayNorth * dtSec * dtSec;
        x[2] += x[5] * dtSec + 0.5 * azUp * dtSec * dtSec;
        x[3] += axEast * dtSec;
        x[4] += ayNorth * dtSec;
        x[5] += azUp * dtSec;
    }

    private static final class MatchedPair {
        final String key;
        final RawGnssTypes.SignalBand band;
        final RawGnssTypes.SatObs baseObs;
        final RawGnssTypes.SatObs roverObs;
        final double sdCodeM;            // Rover - timeAligned(Base) pseudorange
        final double sdCarrierM;         // Rover - timeAligned(Base) carrier phase
        boolean carrierValid;
        double codeVarM2;
        final double carrierVarM2;
        final double[] losEnu;           // Unit vector [eE, eN, eU] from Base to Satellite
        double pivotScore;

        MatchedPair(
                String key, RawGnssTypes.SignalBand band,
                RawGnssTypes.SatObs baseObs, RawGnssTypes.SatObs roverObs,
                double sdCodeM, double sdCarrierM, boolean carrierValid,
                double codeVarM2, double carrierVarM2, double[] losEnu, double pivotScore) {
            this.key = key;
            this.band = band;
            this.baseObs = baseObs;
            this.roverObs = roverObs;
            this.sdCodeM = sdCodeM;
            this.sdCarrierM = sdCarrierM;
            this.carrierValid = carrierValid;
            this.codeVarM2 = codeVarM2;
            this.carrierVarM2 = carrierVarM2;
            this.losEnu = losEnu;
            this.pivotScore = pivotScore;
        }
    }

    private static double towDelta(double newer, double older) {
        double dt = newer - older;
        if (dt > 302400.0) dt -= 604800.0;
        if (dt < -302400.0) dt += 604800.0;
        return dt;
    }

    private static double median(double[] values, int count) {
        Arrays.sort(values, 0, count);
        return (values[count / 2] + values[(count - 1) / 2]) * 0.5;
    }

    // Common clock offsets affect all signals from one receiver/band. Derive the
    // center and a conservative scale from peers before choosing a DD pivot.
    private static double[] robustCenterAndGate(double[] residuals) {
        double[] work = new double[residuals.length];
        int n = 0;
        for (double r : residuals) if (Double.isFinite(r)) work[n++] = r;
        if (n < 5) return null;
        double center = median(work, n);
        for (int i = 0; i < n; i++) work[i] = Math.abs(work[i] - center);
        return new double[]{center, 5.0 * 1.4826 * median(work, n)};
    }

    private void screenCode(List<MatchedPair> group, double dt) {
        if (!initialized || group.size() < 5) return;
        // Project a *copy* of the state. IMU propagation may already have used some of dt.
        double remaining = staticBaseMode ? 0 : Math.max(0, dt - imuPredictionSec);
        double[] predicted = {x[0] + x[3] * remaining, x[1] + x[4] * remaining, x[2] + x[5] * remaining};
        double[] residual = new double[group.size()];
        for (int i = 0; i < group.size(); i++) {
            MatchedPair p = group.get(i);
            residual[i] = p.sdCodeM + dot3(p.losEnu, predicted);
        }
        double[] robust = robustCenterAndGate(residual);
        if (robust == null) return;
        for (int i = 0; i < group.size(); i++) {
            MatchedPair p = group.get(i);
            double error = Math.abs(residual[i] - robust[0]);
            double[] h = p.losEnu;
            double variance = p.codeVarM2 + projectPosVar(h[0], h[1], h[2]);
            if (error > Math.max(robust[1], 4.0 * Math.sqrt(variance))) {
                p.codeVarM2 += error * error;
                p.pivotScore = 0; // A bright reflection on the pivot would bias every DD row.
            }
        }
    }

    // Suzuki (2023), Eq. 4, adapted to each handset separately with common-mode removal.
    // ADR and Android pseudorange rate have the same sign and are already in metres.
    private void screenPhaseRate(List<MatchedPair> group, boolean base, double dt, double age) {
        if (group.size() < 5 || !(dt > 0 && dt <= MAX_CONTINUITY_SEC)) return;
        double[] residual = new double[group.size()];
        Arrays.fill(residual, Double.NaN);
        for (int i = 0; i < group.size(); i++) {
            MatchedPair p = group.get(i), prev = previousSignals.get(p.key);
            if (prev == null || !prev.carrierValid || !p.carrierValid) continue;
            RawGnssTypes.SatObs a = base ? prev.baseObs : prev.roverObs;
            RawGnssTypes.SatObs b = base ? p.baseObs : p.roverObs;
            if (Math.abs(a.dopplerRangeRateMps) < 10000 && Math.abs(b.dopplerRangeRateMps) < 10000) {
                residual[i] = (b.carrierPhaseM - a.carrierPhaseM)
                        - 0.5 * dt * (a.dopplerRangeRateMps + b.dopplerRangeRateMps);
            }
        }
        double[] robust = robustCenterAndGate(residual);
        if (robust == null) return;
        for (int i = 0; i < group.size(); i++) {
            double error = Math.abs(residual[i] - robust[0]);
            if (error > Math.max(Math.max(1.0, dt), robust[1])) {
                MatchedPair p = group.get(i);
                p.carrierValid = false; // prune ambiguity before TDCP, reacquire on a new arc
                p.pivotScore = 0;
                // A bad Base rate could also have corrupted code alignment. Preserve synchronous code.
                if (base && age > 0) p.codeVarM2 += Math.pow(2.0 * error * age / dt, 2);
            }
        }
    }

    private static boolean validReference(RawGnssTypes.GnssEpoch e) {
        return e.hasApproxWgs84 && Math.abs(e.approxLatDeg) <= 90.0
                && Math.abs(e.approxLonDeg) <= 180.0 && Math.abs(e.approxAltM) < 20000.0;
    }

    /** Keep at most one observation per physical signal, even on HALs reporting duplicate codes. */
    private static Map<String, RawGnssTypes.SatObs> indexObservations(RawGnssTypes.GnssEpoch e) {
        Map<String, RawGnssTypes.SatObs> out = new LinkedHashMap<>();
        for (RawGnssTypes.SatObs s : e.observations) {
            if (s == null || s.band == null || s.constellation != s.band.constellation
                    || s.svid <= 0 || s.svid > 255
                    || !(s.elevationDeg >= MIN_ELEVATION_DEG && s.elevationDeg <= 90)
                    || !(s.azimuthDeg >= 0 && s.azimuthDeg <= 360)
                    || !(s.cn0DbHz >= MIN_CN0_DBHZ && s.cn0DbHz <= 80)
                    || !(s.pseudorangeM > 1e7 && s.pseudorangeM < 4.5e7)
                    || !(s.pseudorangeSigmaM > 0 && s.pseudorangeSigmaM < 100)) continue;
            if (s.hasExactSatEcef) {
                double r = Math.hypot(Math.hypot(s.satX, s.satY), s.satZ);
                if (!(r > 1.5e7 && r < 5e7)) continue;
            }
            RawGnssTypes.SatObs old = out.get(s.key());
            if (old == null || (s.isCarrierContinuous() != old.isCarrierContinuous()
                    ? s.isCarrierContinuous() : s.cn0DbHz > old.cn0DbHz)) out.put(s.key(), s);
        }
        return out;
    }

    private double[] lineOfSight(RawGnssTypes.SatObs s) {
        if (hasRefLla) return BroadcastEphemeris.computeEnuLosUnitVector(s, refLatDeg, refLonDeg, refAltM);
        // An arbitrary default latitude/longitude would rotate an otherwise valid ECEF vector.
        double az = Math.toRadians(s.azimuthDeg), el = Math.toRadians(s.elevationDeg);
        return new double[]{Math.sin(az) * Math.cos(el), Math.cos(az) * Math.cos(el), Math.sin(el)};
    }

    private static double[] ddRow(MatchedPair pivot, MatchedPair sat) {
        return new double[]{pivot.losEnu[0] - sat.losEnu[0], pivot.losEnu[1] - sat.losEnu[1],
                pivot.losEnu[2] - sat.losEnu[2]};
    }

    /** Distinct directions, independent of how many bands the same satellite transmits. */
    private static final class Geometry {
        final Set<Integer> satellites = new HashSet<>();
        final Set<Long> pairs = new HashSet<>();
        final List<double[]> rows = new ArrayList<>();

        void add(MatchedPair pivot, MatchedPair sat) {
            int a = satelliteId(pivot), b = satelliteId(sat);
            satellites.add(a);
            satellites.add(b);
            long key = ((long) Math.min(a, b) << 32) | Math.max(a, b);
            if (pairs.add(key)) rows.add(ddRow(pivot, sat));
        }

        boolean usable() {
            return satellites.size() >= 4 && PrecisionJudge.usableGeometry(rows.toArray(new double[0][]));
        }
    }

    private static int satelliteId(MatchedPair p) {
        return (p.band.constellation << 8) | p.roverObs.svid;
    }

    /** Returns null for stale, duplicated or unobservable pairs. No predicted placeholder enters the judge. */
    public RawGnssTypes.BaselineSolution processEpochPair(
            RawGnssTypes.GnssEpoch baseEpoch, RawGnssTypes.GnssEpoch roverEpoch) {
        if (baseEpoch == null || roverEpoch == null) return null;
        if (!(baseEpoch.gpsTowSec >= 0 && baseEpoch.gpsTowSec < 604800
                && roverEpoch.gpsTowSec >= 0 && roverEpoch.gpsTowSec < 604800)) return null;
        double dtAlign = towDelta(roverEpoch.gpsTowSec, baseEpoch.gpsTowSec);
        double ageSec = Math.abs(dtAlign);
        if (ageSec > MAX_DIFF_AGE_SEC) return null;
        double dtEpoch = towDelta(roverEpoch.gpsTowSec, lastTowSec);
        double dtBase = towDelta(baseEpoch.gpsTowSec, lastBaseTowSec);
        if (initialized) {
            if (baseEpoch.clockDiscontinuityCount != lastBaseClock
                    || roverEpoch.clockDiscontinuityCount != lastRoverClock
                    || dtEpoch > MAX_CONTINUITY_SEC || dtBase > MAX_CONTINUITY_SEC) {
                reset();
            } else if (dtBase < 0.001 || dtEpoch < 0.001) {
                return null;
            }
        }

        if (validReference(baseEpoch)) {
            refLatDeg = baseEpoch.approxLatDeg;
            refLonDeg = baseEpoch.approxLonDeg;
            refAltM = baseEpoch.approxAltM;
            hasRefLla = true;
        } else if (!hasRefLla && validReference(roverEpoch)) {
            refLatDeg = roverEpoch.approxLatDeg;
            refLonDeg = roverEpoch.approxLonDeg;
            refAltM = roverEpoch.approxAltM;
            hasRefLla = true;
        }

        // 1. Index valid Base observations by (Band:SVID)
        Map<String, RawGnssTypes.SatObs> baseMap = indexObservations(baseEpoch);

        // 2. Match common-view signals and time-align Base to Rover's exact GPS TOW via Doppler range-rate
        Map<RawGnssTypes.SignalBand, List<MatchedPair>> byBand = new EnumMap<>(RawGnssTypes.SignalBand.class);
        double currentBaselineNorm = initialized ? Math.sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) : 20.0;

        for (RawGnssTypes.SatObs r : indexObservations(roverEpoch).values()) {
            RawGnssTypes.SatObs b = baseMap.get(r.key());
            if (b == null) continue;

            // Only the fixed phone's rate is valid for extrapolating the fixed phone.
            double dopplerRate = dtAlign == 0.0 ? 0.0 : b.dopplerRangeRateMps;
            if (!(Math.abs(dopplerRate) < 10000)) continue;
            double bCodeAligned = b.pseudorangeM + dopplerRate * dtAlign;
            double sdCode = r.pseudorangeM - bCodeAligned;

            boolean carrierOk = b.isCarrierContinuous() && r.isCarrierContinuous();
            double sdCarrier = 0.0;
            if (carrierOk) {
                double bCarrierAligned = b.carrierPhaseM + dopplerRate * dtAlign;
                sdCarrier = r.carrierPhaseM - bCarrierAligned;
            }

            // Elevation + C/N0 dependent smartphone stochastic model
            double elRad = Math.toRadians(Math.max(15.0, 0.5 * (b.elevationDeg + r.elevationDeg)));
            double sinEl2 = Math.sin(elRad) * Math.sin(elRad);
            double effCn0 = Math.min(b.cn0DbHz, r.cn0DbHz);
            double snrFactor = Math.pow(10.0, Math.max(0.0, 42.0 - effCn0) / 10.0);

            // L5 / B2a / E5a wideband signals have ~3x lower code multipath than L1/B1I
            double baseCodeSigma = r.band.widebandLowMultipath ? 1.35 : 3.60;
            double basePhaseSigma = r.band.widebandLowMultipath ? 0.0055 : 0.0075;

            // Account honestly for GnssStatus Az/El quantization if exact ECEF ephemeris is absent
            boolean exactEph = hasRefLla && (b.hasExactSatEcef || r.hasExactSatEcef);
            double losQuantVar = exactEph ? 0.0 : Math.pow(0.0045 * Math.max(5.0, currentBaselineNorm), 2);

            double codeVar = Math.max(2.0 * baseCodeSigma * baseCodeSigma / sinEl2 * snrFactor,
                    b.pseudorangeSigmaM * b.pseudorangeSigmaM + r.pseudorangeSigmaM * r.pseudorangeSigmaM) + losQuantVar;
            double phaseVar = Math.max(2.0 * basePhaseSigma * basePhaseSigma / sinEl2 * Math.sqrt(snrFactor),
                    carrierOk ? b.carrierSigmaM * b.carrierSigmaM + r.carrierSigmaM * r.carrierSigmaM : 0)
                    + Math.pow(RawGnssTypes.SatObs.MAX_RATE_SIGMA_MPS * ageSec, 2)
                    + Math.pow(0.5 * ageSec * ageSec, 2) + losQuantVar;

            double[] losB = lineOfSight(b), losR = lineOfSight(r);
            if (!(dot3(losB, losR) > 0.995)) continue;
            if (exactEph && !b.hasExactSatEcef) losB = losR;
            if (exactEph && !r.hasExactSatEcef) losR = losB;
            double[] los = new double[]{
                    0.5 * (losB[0] + losR[0]),
                    0.5 * (losB[1] + losR[1]),
                    0.5 * (losB[2] + losR[2])
            };
            double norm = Math.sqrt(los[0] * los[0] + los[1] * los[1] + los[2] * los[2]);
            if (norm > 1e-6) {
                los[0] /= norm;
                los[1] /= norm;
                los[2] /= norm;
            }

            double score = Math.sin(elRad) * Math.pow(10.0, effCn0 / 30.0) * (carrierOk ? 2.0 : 0.5);
            MatchedPair mp = new MatchedPair(r.key(), r.band, b, r, sdCode, sdCarrier, carrierOk,
                    codeVar, phaseVar, los, score);
            byBand.computeIfAbsent(r.band, k -> new ArrayList<>()).add(mp);
        }

        // Collect all bands with >= 2 common satellites so Double-Differences can be formed
        List<List<MatchedPair>> activeGroups = new ArrayList<>();
        Geometry code = new Geometry(), carrier = new Geometry(), continuous = new Geometry();
        Set<Integer> primary = new HashSet<>(), secondary = new HashSet<>();
        int totalCommon = 0;
        for (List<MatchedPair> group : byBand.values()) {
            if (group.size() < 2) continue;
            screenCode(group, dtEpoch);
            screenPhaseRate(group, true, dtBase, ageSec);
            screenPhaseRate(group, false, dtEpoch, ageSec);
            group.sort((a, b) -> a.carrierValid != b.carrierValid
                    ? Boolean.compare(b.carrierValid, a.carrierValid)
                    : Double.compare(b.pivotScore, a.pivotScore));
            activeGroups.add(group);
            MatchedPair pivot = group.get(0), continuousPivot = null;
            totalCommon += group.size();
            for (MatchedPair sat : group) {
                (sat.band.widebandLowMultipath ? secondary : primary).add(satelliteId(sat));
                if (sat != pivot) code.add(pivot, sat);
                if (!sat.carrierValid) continue;
                if (sat != pivot) carrier.add(pivot, sat);
                if (prevSingleDiffCarrier.containsKey(sat.key)) {
                    if (continuousPivot == null) continuousPivot = sat;
                    else continuous.add(continuousPivot, sat);
                }
            }
        }
        if (!code.usable()) {
            reset();
            return null;
        }
        primary.retainAll(secondary);
        int totalDualFreq = primary.size();
        double[][] ddGeometryH = code.rows.toArray(new double[0][]);
        boolean continued = continuous.usable();
        // A newly locked set cannot inherit the previous carrier anchor, even if the
        // number of locked satellites happens to remain unchanged.
        if ((knownBaselineCalibrated || pendingCalibEpochsRemaining > 0)
                && (!carrier.usable() || (initialized && !continued))) {
            reset();
        }
        lastBaseClock = baseEpoch.clockDiscontinuityCount;
        lastRoverClock = roverEpoch.clockDiscontinuityCount;
        lastBaseTowSec = baseEpoch.gpsTowSec;

        // 3. Initial WLS Double-Difference Pseudorange seed on first valid epoch
        if (!initialized) {
            double[] initBaseline = solveCodeDoubleDifferenceWls(activeGroups);
            if (initBaseline == null || !(Math.sqrt(dot3(initBaseline, initBaseline)) <= 10000)) {
                reset();
                return null;
            }
            initFilterState(initBaseline, roverEpoch.gpsTowSec);
        } else {
            predictKinematicFilter(dtEpoch);
            lastTowSec = roverEpoch.gpsTowSec;
        }

        // 4. Prune unlocked / cycle-slipped carrier phase bias states & register newly locked signals
        syncCarrierBiasStates(activeGroups);

        // 5. Apply 999ROBOT Known-Origin 3-second Fast Calibration if active!
        if (pendingCalibEpochsRemaining > 0) {
            applyKnownBaselineAnchorUpdate(pendingCalibE, pendingCalibN, pendingCalibU, 0.015);
            pendingCalibEpochsRemaining--;
            if (pendingCalibEpochsRemaining == 0) {
                knownBaselineCalibrated = true;
            }
        }

        // 6. Ambiguity-Free TDCP (Time-Differenced Carrier Phase) relative motion update!
        int tdcpCount = continued ? applyTdcpRelativeDisplacementUpdate(activeGroups, roverEpoch.gpsTowSec) : 0;

        // 7. Sequential Kalman Measurement Updates for Double-Differenced Code & Float Carrier Phase
        double postFitChi2 = 0.0;
        int dof = 0;
        Geometry accepted = new Geometry();

        for (List<MatchedPair> group : activeGroups) {
            MatchedPair pivot = group.get(0);
            for (int i = 1; i < group.size(); i++) {
                MatchedPair sat = group.get(i);
                double hx = -(sat.losEnu[0] - pivot.losEnu[0]);
                double hy = -(sat.losEnu[1] - pivot.losEnu[1]);
                double hz = -(sat.losEnu[2] - pivot.losEnu[2]);

                // (a) Double-Differenced Pseudorange update
                double zCode = sat.sdCodeM - pivot.sdCodeM;
                double rCode = sat.codeVarM2 + pivot.codeVarM2;
                double predCode = hx * x[0] + hy * x[1] + hz * x[2];
                double innovCode = zCode - predCode;
                // Robust Huber gate at 3.5 sigma against severe urban pseudorange reflections
                double codeGate = 3.5 * Math.sqrt(rCode + projectPosVar(hx, hy, hz));
                double effRCode = Math.abs(innovCode) > codeGate
                        ? rCode * Math.pow(Math.abs(innovCode) / codeGate, 2)
                        : rCode;
                double postResCode = kalmanScalarPosUpdate(hx, hy, hz, zCode, effRCode);
                postFitChi2 += (postResCode * postResCode) / effRCode;
                dof++;

                // (b) Double-Differenced Continuous Carrier-Phase update
                if (pivot.carrierValid && sat.carrierValid) {
                    int idxSat = biasStateIndex(sat.key);
                    int idxPiv = biasStateIndex(pivot.key);
                    if (idxSat >= 6 && idxPiv >= 6) {
                        double zPhi = sat.sdCarrierM - pivot.sdCarrierM;
                        double rPhi = sat.carrierVarM2 + pivot.carrierVarM2;
                        double predPhi = hx * x[0] + hy * x[1] + hz * x[2] + (x[idxSat] - x[idxPiv]);
                        double innovPhi = zPhi - predPhi;
                        double sPrior = rPhi + projectCarrierVar(hx, hy, hz, idxSat, idxPiv);

                        // Cycle-slip / unmodeled jump detector: if carrier innovation > 4.5 sigma & > 8 cm, re-seed bias!
                        if (Math.abs(innovPhi) > Math.max(0.08, 4.5 * Math.sqrt(sPrior))) {
                            setBiasState(idxSat, sat, pivot);
                        } else {
                            double postResPhi = kalmanScalarCarrierUpdate(hx, hy, hz, idxSat, idxPiv, zPhi, rPhi);
                            accepted.add(pivot, sat);
                            postFitChi2 += (postResPhi * postResPhi) / rPhi;
                            dof++;
                        }
                    }
                }
            }
        }

        if (!accepted.usable()) {
            knownBaselineCalibrated = false;
            pendingCalibEpochsRemaining = 0;
        }

        // 8. Save motion-compensated SD observations for the next TDCP step.
        prevSyncTowSec = roverEpoch.gpsTowSec;
        prevPosEnu = new double[]{x[0], x[1], x[2]};
        prevSingleDiffCarrier.clear();
        previousSignals.clear();
        for (List<MatchedPair> group : activeGroups) {
            for (MatchedPair mp : group) {
                if (mp.carrierValid) {
                    previousSignals.put(mp.key, mp);
                    prevSingleDiffCarrier.put(mp.key, mp.sdCarrierM + dot3(mp.losEnu, prevPosEnu));
                }
            }
        }

        // 9. Optional Partial Integer Ambiguity Ratio Check (for homogeneous dual-frequency receivers)
        double[] fixAttempt = !knownBaselineCalibrated && pendingCalibEpochsRemaining == 0
                && tdcpCount >= 4 && ageSec <= 0.12 && totalDualFreq >= 5 && accepted.usable()
                ? tryConservativeBootstrappedFix(activeGroups) : null;
        double outE = x[0], outN = x[1], outU = x[2];
        double[][] outCov = topLeft3x3(P);
        boolean fixedOrCalibrated = knownBaselineCalibrated;
        double ratio = 1.0;
        if (fixAttempt != null) {
            outE = fixAttempt[0];
            outN = fixAttempt[1];
            outU = fixAttempt[2];
            ratio = fixAttempt[3];
            fixedOrCalibrated = true;
            // Fixed carrier covariance tightening (capped conservatively at 1.5 cm 1-sigma)
            for (int a = 0; a < 3; a++) {
                for (int b = 0; b < 3; b++) {
                    outCov[a][b] *= 0.35;
                }
                outCov[a][a] = Math.max(outCov[a][a], 0.015 * 0.015);
            }
        }

        int effectiveDof = Math.max(1, dof - 3);
        RawGnssTypes.BaselineSolution solution = judge.buildJudgedSolution(
                roverEpoch.gpsTowSec,
                outE, outN, outU,
                x[3], x[4], x[5],
                outCov, ddGeometryH,
                totalCommon, accepted.satellites.size(), totalDualFreq, tdcpCount,
                fixedOrCalibrated, ratio, ageSec, postFitChi2, effectiveDof);
        if (solution == null) reset();
        return solution;
    }

    private double[] solveCodeDoubleDifferenceWls(List<List<MatchedPair>> groups) {
        double[][] hth = new double[3][3];
        double[] htz = new double[3];
        for (List<MatchedPair> g : groups) {
            MatchedPair piv = g.get(0);
            for (int i = 1; i < g.size(); i++) {
                MatchedPair s = g.get(i);
                double[] h = new double[]{
                        -(s.losEnu[0] - piv.losEnu[0]),
                        -(s.losEnu[1] - piv.losEnu[1]),
                        -(s.losEnu[2] - piv.losEnu[2])
                };
                double z = s.sdCodeM - piv.sdCodeM;
                double w = 1.0 / (s.codeVarM2 + piv.codeVarM2);
                for (int r = 0; r < 3; r++) {
                    htz[r] += h[r] * w * z;
                    for (int c = 0; c < 3; c++) {
                        hth[r][c] += h[r] * w * h[c];
                    }
                }
            }
        }
        // Small Tikhonov regularization in case initial geometry is weak
        hth[0][0] += 1e-4;
        hth[1][1] += 1e-4;
        hth[2][2] += 1e-4;
        double[][] inv = PrecisionJudge.invert3x3(hth);
        if (inv == null) return null;
        return new double[]{
                inv[0][0] * htz[0] + inv[0][1] * htz[1] + inv[0][2] * htz[2],
                inv[1][0] * htz[0] + inv[1][1] * htz[1] + inv[1][2] * htz[2],
                inv[2][0] * htz[0] + inv[2][1] * htz[1] + inv[2][2] * htz[2]
        };
    }

    private void initFilterState(double[] posEnu, double towSec) {
        initialized = true;
        lastTowSec = towSec;
        biasKeys.clear();
        x = new double[]{posEnu[0], posEnu[1], posEnu[2], 0.0, 0.0, 0.0};
        P = new double[6][6];
        P[0][0] = 9.0;
        P[1][1] = 9.0;
        P[2][2] = 16.0;
        P[3][3] = staticBaseMode ? 1e-4 : 1.0;
        P[4][4] = staticBaseMode ? 1e-4 : 1.0;
        P[5][5] = staticBaseMode ? 1e-4 : 0.5;
    }

    private void predictKinematicFilter(double dt) {
        int n = x.length;
        if (!staticBaseMode) {
            // A caller supplying high-rate IMU has already advanced the mean for part of dt.
            // The covariance still needs the full epoch-to-epoch transition.
            double remaining = Math.max(0, dt - imuPredictionSec);
            x[0] += x[3] * remaining;
            x[1] += x[4] * remaining;
            x[2] += x[5] * remaining;
            imuPredictionSec = 0;

            for (int axis = 0; axis < 3; axis++) {
                int vAxis = axis + 3;
                // P_pos_new = P_pp + dt*(P_pv + P_vp) + dt^2 * P_vv
                double pPP = P[axis][axis];
                double pPV = P[axis][vAxis];
                double pVV = P[vAxis][vAxis];

                for (int j = 0; j < n; j++) {
                    if (j != axis && j != vAxis) {
                        P[axis][j] += dt * P[vAxis][j];
                        P[j][axis] = P[axis][j];
                    }
                }
                P[axis][axis] = pPP + 2.0 * dt * pPV + dt * dt * pVV;
                P[axis][vAxis] = pPV + dt * pVV;
                P[vAxis][axis] = P[axis][vAxis];
            }
        }

        // Continuous white-noise acceleration process noise Q
        double sa2 = kinematicAccelSigmaMps2 * kinematicAccelSigmaMps2;
        double qPos = 0.25 * Math.pow(dt, 4) * sa2 + (staticBaseMode ? 1e-6 : 1e-4) * dt;
        double qCross = 0.5 * Math.pow(dt, 3) * sa2;
        double qVel = dt * dt * sa2 + (staticBaseMode ? 1e-6 : 0.02) * dt;
        for (int axis = 0; axis < 3; axis++) {
            double vScale = (axis == 2) ? 0.5 : 1.0; // vertical robot motion on ground is smoother than horizontal
            P[axis][axis] += qPos * vScale;
            if (!staticBaseMode) {
                P[axis][axis + 3] += qCross * vScale;
                P[axis + 3][axis] += qCross * vScale;
                P[axis + 3][axis + 3] += qVel * vScale;
            }
        }

        // Tiny random-walk on float carrier biases (1e-7 m^2/s) for smartphone thermal phase drift
        for (int i = 6; i < n; i++) {
            P[i][i] += 1e-7 * dt;
        }
    }

    private void syncCarrierBiasStates(List<List<MatchedPair>> activeGroups) {
        Map<String, MatchedPair> lockedNow = new LinkedHashMap<>();
        for (List<MatchedPair> g : activeGroups) {
            for (MatchedPair mp : g) {
                if (mp.carrierValid) {
                    lockedNow.put(mp.key, mp);
                }
            }
        }

        // Remove any bias state whose signal lost lock or experienced a hardware ADR cycle slip / reset
        for (int i = biasKeys.size() - 1; i >= 0; i--) {
            String key = biasKeys.get(i);
            if (!lockedNow.containsKey(key)) {
                removeStateDimension(6 + i);
                biasKeys.remove(i);
            }
        }

        // Use a surviving bias from the same band as the clock reference on reacquisition.
        // If the entire band is new, all of its measurements already share one clock epoch.
        for (List<MatchedPair> group : activeGroups) {
            MatchedPair reference = null;
            for (MatchedPair mp : group) {
                if (biasKeys.contains(mp.key)) { reference = mp; break; }
            }
            for (MatchedPair mp : group) {
                if (mp.carrierValid && !biasKeys.contains(mp.key)) {
                    appendBiasDimension(mp.key);
                    setBiasState(x.length - 1, mp, reference);
                }
            }
        }
    }

    private int applyTdcpRelativeDisplacementUpdate(List<List<MatchedPair>> activeGroups, double currentTow) {
        if (prevPosEnu == null || !Double.isFinite(prevSyncTowSec)) return 0;
        double dt = currentTow - prevSyncTowSec;
        if (dt > 302400.0) dt -= 604800.0;
        if (dt < -302400.0) dt += 604800.0;
        if (dt <= 0.0 || dt > 2.5) return 0;

        // Solve least-squares 3D frame-to-frame delta displacement dB = b(t_k) - b(t_{k-1}) purely from TDCP!
        List<double[]> rows = new ArrayList<>();
        List<Double> obsZ = new ArrayList<>();
        List<Double> vars = new ArrayList<>();

        for (List<MatchedPair> group : activeGroups) {
            MatchedPair tdcpPivot = null;
            double pivDeltaPhi = 0.0;
            for (MatchedPair cand : group) {
                if (cand.carrierValid && prevSingleDiffCarrier.containsKey(cand.key)) {
                    tdcpPivot = cand;
                    pivDeltaPhi = cand.sdCarrierM + dot3(cand.losEnu, prevPosEnu) - prevSingleDiffCarrier.get(cand.key);
                    break;
                }
            }
            if (tdcpPivot == null) continue;

            for (MatchedPair sat : group) {
                if (sat == tdcpPivot || !sat.carrierValid) continue;
                Double prevSd = prevSingleDiffCarrier.get(sat.key);
                if (prevSd == null) continue;

                double satDeltaPhi = sat.sdCarrierM + dot3(sat.losEnu, prevPosEnu) - prevSd;
                double ddTdcp = satDeltaPhi - pivDeltaPhi;
                double hx = -(sat.losEnu[0] - tdcpPivot.losEnu[0]);
                double hy = -(sat.losEnu[1] - tdcpPivot.losEnu[1]);
                double hz = -(sat.losEnu[2] - tdcpPivot.losEnu[2]);

                // Cycle-slip outlier screen against predicted displacement
                double predDx = x[0] - prevPosEnu[0];
                double predDy = x[1] - prevPosEnu[1];
                double predDz = x[2] - prevPosEnu[2];
                double resid = ddTdcp - (hx * predDx + hy * predDy + hz * predDz);
                if (Math.abs(resid) < 0.35) {
                    rows.add(new double[]{hx, hy, hz});
                    obsZ.add(ddTdcp);
                    vars.add(2.0 * (sat.carrierVarM2 + tdcpPivot.carrierVarM2));
                }
            }
        }

        if (!PrecisionJudge.usableGeometry(rows.toArray(new double[0][]))) return 0;

        // Solve TDCP delta displacement [dE, dN, dU] and update velocity + smooth relative trajectory
        double[][] hth = new double[3][3];
        double[] htz = new double[3];
        for (int i = 0; i < rows.size(); i++) {
            double[] h = rows.get(i);
            double w = 1.0 / Math.max(1e-5, vars.get(i));
            double z = obsZ.get(i);
            for (int r = 0; r < 3; r++) {
                htz[r] += h[r] * w * z;
                for (int c = 0; c < 3; c++) {
                    hth[r][c] += h[r] * w * h[c];
                }
            }
        }
        double[][] covDelta = PrecisionJudge.invert3x3(hth);
        if (covDelta == null) return 0;

        double dE = covDelta[0][0] * htz[0] + covDelta[0][1] * htz[1] + covDelta[0][2] * htz[2];
        double dN = covDelta[1][0] * htz[0] + covDelta[1][1] * htz[1] + covDelta[1][2] * htz[2];
        double dU = covDelta[2][0] * htz[0] + covDelta[2][1] * htz[1] + covDelta[2][2] * htz[2];

        // A slip can pass the prediction gate and still be inconsistent with the
        // fitted displacement. Reject this velocity update if redundancy exposes it.
        if (rows.size() > 3) {
            for (int i = 0; i < rows.size(); i++) {
                double[] h = rows.get(i);
                double r = obsZ.get(i) - (h[0] * dE + h[1] * dN + h[2] * dU);
                if (!(Math.abs(r) <= Math.max(0.08, 4.5 * Math.sqrt(vars.get(i))))) return 0;
            }
        }

        if (!staticBaseMode) {
            // Update velocity state directly with millimeter/s TDCP precision!
            kalmanScalarSingleStateUpdate(3, dE / dt, Math.max(1e-4, covDelta[0][0] / (dt * dt)));
            kalmanScalarSingleStateUpdate(4, dN / dt, Math.max(1e-4, covDelta[1][1] / (dt * dt)));
            kalmanScalarSingleStateUpdate(5, dU / dt, Math.max(1e-4, covDelta[2][2] / (dt * dt)));
        }
        return rows.size();
    }

    private void applyKnownBaselineAnchorUpdate(double trueE, double trueN, double trueU, double sigmaM) {
        double r = sigmaM * sigmaM;
        kalmanScalarSingleStateUpdate(0, trueE, r);
        kalmanScalarSingleStateUpdate(1, trueN, r);
        kalmanScalarSingleStateUpdate(2, trueU, r * 1.5);
        if (!staticBaseMode) {
            kalmanScalarSingleStateUpdate(3, 0.0, 0.01);
            kalmanScalarSingleStateUpdate(4, 0.0, 0.01);
            kalmanScalarSingleStateUpdate(5, 0.0, 0.01);
        }
    }

    /**
     * Conservative Partial Integer Ambiguity Check:
     * Only attempts integer rounding when half-cycle is resolved on dual-frequency/clean channels,
     * float DD ambiguity std < 0.14 cycles, and bootstrapped ratio test >= 3.0.
     */
    private double[] tryConservativeBootstrappedFix(List<List<MatchedPair>> activeGroups) {
        List<int[]> ddPairs = new ArrayList<>();
        List<Double> wavelengths = new ArrayList<>();
        List<double[]> hRows = new ArrayList<>();
        List<Double> zCarrier = new ArrayList<>();
        List<Double> rVars = new ArrayList<>();

        for (List<MatchedPair> g : activeGroups) {
            MatchedPair piv = g.get(0);
            if (!piv.carrierValid || !piv.baseObs.isHalfCycleResolved() || !piv.roverObs.isHalfCycleResolved()) {
                continue;
            }
            int idxPiv = biasStateIndex(piv.key);
            if (idxPiv < 6) continue;

            for (int i = 1; i < g.size(); i++) {
                MatchedPair s = g.get(i);
                if (!s.carrierValid || !s.baseObs.isHalfCycleResolved() || !s.roverObs.isHalfCycleResolved()) {
                    continue;
                }
                int idxSat = biasStateIndex(s.key);
                if (idxSat < 6) continue;

                double ddBiasVar = P[idxSat][idxSat] + P[idxPiv][idxPiv] - 2.0 * P[idxSat][idxPiv];
                double lam = s.band.wavelengthM;
                double cycleStd = Math.sqrt(Math.max(0.0, ddBiasVar)) / lam;
                if (cycleStd <= 0.14) {
                    ddPairs.add(new int[]{idxSat, idxPiv});
                    wavelengths.add(lam);
                    hRows.add(new double[]{
                            -(s.losEnu[0] - piv.losEnu[0]),
                            -(s.losEnu[1] - piv.losEnu[1]),
                            -(s.losEnu[2] - piv.losEnu[2])
                    });
                    zCarrier.add(s.sdCarrierM - piv.sdCarrierM);
                    rVars.add(s.carrierVarM2 + piv.carrierVarM2);
                }
            }
        }

        if (ddPairs.size() < 4 || !PrecisionJudge.usableGeometry(hRows.toArray(new double[0][]))) return null;

        double bestCost = 0.0;
        double worstGapMin = Double.POSITIVE_INFINITY;
        double[] fixedBiasMeters = new double[ddPairs.size()];
        for (int i = 0; i < ddPairs.size(); i++) {
            int iSat = ddPairs.get(i)[0];
            int iPiv = ddPairs.get(i)[1];
            double lam = wavelengths.get(i);
            double floatCycles = (x[iSat] - x[iPiv]) / lam;
            long nearest = Math.round(floatCycles);
            double frac = Math.abs(floatCycles - nearest);
            if (frac > 0.18) return null; // Reject non-integer smartphone hardware phase bias!
            double varCycles = Math.max(1e-4, (P[iSat][iSat] + P[iPiv][iPiv] - 2.0 * P[iSat][iPiv]) / (lam * lam));
            double d1 = frac * frac / varCycles;
            double d2 = (1.0 - frac) * (1.0 - frac) / varCycles;
            bestCost += d1;
            worstGapMin = Math.min(worstGapMin, d2 - d1);
            fixedBiasMeters[i] = nearest * lam;
        }

        double secondBestCost = bestCost + worstGapMin;
        double ratio = secondBestCost / Math.max(1e-6, bestCost);
        if (ratio < 3.0) return null;

        // Re-solve precision ENU baseline using fixed integer carrier phases
        double[][] hth = new double[3][3];
        double[] htz = new double[3];
        for (int i = 0; i < hRows.size(); i++) {
            double[] h = hRows.get(i);
            double zCorr = zCarrier.get(i) - fixedBiasMeters[i];
            double w = 1.0 / Math.max(1e-6, rVars.get(i));
            for (int r = 0; r < 3; r++) {
                htz[r] += h[r] * w * zCorr;
                for (int c = 0; c < 3; c++) {
                    hth[r][c] += h[r] * w * h[c];
                }
            }
        }
        double[][] inv = PrecisionJudge.invert3x3(hth);
        if (inv == null) return null;
        double fe = inv[0][0] * htz[0] + inv[0][1] * htz[1] + inv[0][2] * htz[2];
        double fn = inv[1][0] * htz[0] + inv[1][1] * htz[1] + inv[1][2] * htz[2];
        double fu = inv[2][0] * htz[0] + inv[2][1] * htz[1] + inv[2][2] * htz[2];

        // Sanity check: fixed solution must agree with float EKF within 3.5 sigma
        if (Math.hypot(fe - x[0], fn - x[1]) > Math.min(0.15, 3.5 * Math.sqrt(P[0][0] + P[1][1]))
                || Math.abs(fu - x[2]) > Math.min(0.30, 3.5 * Math.sqrt(P[2][2]))) return null;
        return new double[]{fe, fn, fu, Math.min(ratio, 99.9)};
    }

    private int biasStateIndex(String key) {
        int idx = biasKeys.indexOf(key);
        return idx >= 0 ? (6 + idx) : -1;
    }

    private double projectPosVar(double hx, double hy, double hz) {
        return hx * (P[0][0] * hx + P[0][1] * hy + P[0][2] * hz)
             + hy * (P[1][0] * hx + P[1][1] * hy + P[1][2] * hz)
             + hz * (P[2][0] * hx + P[2][1] * hy + P[2][2] * hz);
    }

    private double projectCarrierVar(double hx, double hy, double hz, int iSat, int iPiv) {
        int n = x.length;
        double[] ph = new double[n];
        for (int r = 0; r < n; r++) {
            ph[r] = P[r][0] * hx + P[r][1] * hy + P[r][2] * hz + P[r][iSat] - P[r][iPiv];
        }
        return hx * ph[0] + hy * ph[1] + hz * ph[2] + ph[iSat] - ph[iPiv];
    }

    private double kalmanScalarPosUpdate(double hx, double hy, double hz, double z, double rVar) {
        int n = x.length;
        double[] ph = new double[n];
        for (int i = 0; i < n; i++) {
            ph[i] = P[i][0] * hx + P[i][1] * hy + P[i][2] * hz;
        }
        double s = hx * ph[0] + hy * ph[1] + hz * ph[2] + rVar;
        double innov = z - (hx * x[0] + hy * x[1] + hz * x[2]);
        double invS = 1.0 / Math.max(1e-12, s);
        for (int i = 0; i < n; i++) {
            double ki = ph[i] * invS;
            x[i] += ki * innov;
            for (int j = i; j < n; j++) {
                P[i][j] -= ki * ph[j];
                P[j][i] = P[i][j];
            }
        }
        return z - (hx * x[0] + hy * x[1] + hz * x[2]);
    }

    private double kalmanScalarCarrierUpdate(
            double hx, double hy, double hz, int iSat, int iPiv, double z, double rVar) {
        int n = x.length;
        double[] ph = new double[n];
        for (int i = 0; i < n; i++) {
            ph[i] = P[i][0] * hx + P[i][1] * hy + P[i][2] * hz + P[i][iSat] - P[i][iPiv];
        }
        double s = hx * ph[0] + hy * ph[1] + hz * ph[2] + ph[iSat] - ph[iPiv] + rVar;
        double innov = z - (hx * x[0] + hy * x[1] + hz * x[2] + x[iSat] - x[iPiv]);
        double invS = 1.0 / Math.max(1e-12, s);
        for (int i = 0; i < n; i++) {
            double ki = ph[i] * invS;
            x[i] += ki * innov;
            for (int j = i; j < n; j++) {
                P[i][j] -= ki * ph[j];
                P[j][i] = P[i][j];
            }
        }
        return z - (hx * x[0] + hy * x[1] + hz * x[2] + x[iSat] - x[iPiv]);
    }

    private void kalmanScalarSingleStateUpdate(int stateIdx, double z, double rVar) {
        int n = x.length;
        double[] ph = new double[n];
        for (int i = 0; i < n; i++) ph[i] = P[i][stateIdx];
        double s = ph[stateIdx] + rVar;
        double innov = z - x[stateIdx];
        double invS = 1.0 / Math.max(1e-12, s);
        for (int i = 0; i < n; i++) {
            double ki = ph[i] * invS;
            x[i] += ki * innov;
            for (int j = i; j < n; j++) {
                P[i][j] -= ki * ph[j];
                P[j][i] = P[i][j];
            }
        }
    }

    /** B_i = B_ref + (SD_i - SD_ref) + (los_i - los_ref)' p, including Jacobian cross-covariances. */
    private void setBiasState(int idx, MatchedPair sat, MatchedPair reference) {
        int ref = reference == null ? -1 : biasStateIndex(reference.key);
        double[] h = ref < 0 ? sat.losEnu : ddRow(sat, reference);
        double noise = sat.carrierVarM2 + (ref < 0 ? 0 : reference.carrierVarM2);
        x[idx] = sat.sdCarrierM + dot3(h, x) + (ref < 0 ? 0 : x[ref] - reference.sdCarrierM);
        for (int i = 0; i < x.length; i++) {
            if (i == idx) continue;
            P[i][idx] = P[idx][i] = dot3(P[i], h) + (ref < 0 ? 0 : P[i][ref]);
        }
        P[idx][idx] = dot3(P[idx], h) + (ref < 0 ? 0 : P[idx][ref]) + Math.max(1e-4, noise);
    }

    private void appendBiasDimension(String key) {
        int oldN = x.length;
        int newN = oldN + 1;
        x = Arrays.copyOf(x, newN);
        double[][] nP = new double[newN][newN];
        for (int r = 0; r < oldN; r++) {
            System.arraycopy(P[r], 0, nP[r], 0, oldN);
        }
        P = nP;
        biasKeys.add(key);
    }

    private void removeStateDimension(int dropIdx) {
        int oldN = x.length;
        int newN = oldN - 1;
        double[] nx = new double[newN];
        double[][] nP = new double[newN][newN];
        int nr = 0;
        for (int r = 0; r < oldN; r++) {
            if (r == dropIdx) continue;
            nx[nr] = x[r];
            int nc = 0;
            for (int c = 0; c < oldN; c++) {
                if (c == dropIdx) continue;
                nP[nr][nc] = P[r][c];
                nc++;
            }
            nr++;
        }
        x = nx;
        P = nP;
    }

    private static double dot3(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double[][] topLeft3x3(double[][] m) {
        return new double[][]{
                {m[0][0], m[0][1], m[0][2]},
                {m[1][0], m[1][1], m[1][2]},
                {m[2][0], m[2][1], m[2][2]}
        };
    }

}
