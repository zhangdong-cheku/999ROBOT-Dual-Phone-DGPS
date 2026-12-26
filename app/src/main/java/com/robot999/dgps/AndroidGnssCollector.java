package com.robot999.dgps;

import android.annotation.SuppressLint;
import android.content.Context;
import android.hardware.*;
import android.location.*;
import android.os.*;
import java.util.*;

/**
 * Android 10+ (API 29 ~ 35) Raw GNSS + Ephemeris + 50 Hz ENU IMU collector.
 *
 * Key Android 10+ adaptations:
 * - API 31+ (Android 12+): Requests GnssMeasurementRequest.Builder().setFullTracking(true)
 *   to disable chipset duty-cycling and maintain continuous carrier phase (ADR).
 * - API 29-30 (Android 10-11): Uses Handler-backed registerGnssMeasurementsCallback.
 * - Anchors FullBiasNanos per HardwareClockDiscontinuityCount to eliminate receiver clock jumps.
 * - Fuses GnssStatus skyplot (Az/El) + decoded GnssNavigationMessage Keplerian orbits.
 */
@SuppressLint("MissingPermission")
public final class AndroidGnssCollector {

    public interface Listener {
        void onEpoch(RawGnssTypes.GnssEpoch epoch, RawGnssTypes.HardwareCapabilityReport capability);
        void onImuLinearAccelEnu(double axEast, double ayNorth, double azUp, double dtSec);
        /** ENU is all NaN when attitude is unavailable. Quiet alone is not zero velocity.
         * Turn rate is positive counterclockwise about Up, or NaN without a reliable gyro. */
        default void onMotion(long ns, double east, double north, double up, double dt,
                              boolean quiet, double turnRateRadSec) {}
        default void onPressure(long ns, double hPa) {}
        default void onFix(Location fix) {}
        default void onHardware(String summary) {}
    }

    private final Context context;
    private final LocationManager locationManager;
    private final MotionSensors motion;
    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final BroadcastEphemeris ephemeris = new BroadcastEphemeris();
    private final Listener listener;

    private boolean running = false;
    private long epochSeq = 0;
    private long sessionStart, lastGps, lastNetwork, lastRaw, lastSkyplot, lastApprox;
    private boolean rawRegistered, fullTrackingRequested, gpsRegistered, networkRegistered;
    private String lastSummary;

    // Continuous clock anchor preventing FullBiasNanos jitter across epochs
    private boolean hasClockAnchor = false;
    private int anchoredDiscontinuityCount = Integer.MIN_VALUE;
    private long anchoredFullBiasNanos = 0L;
    private double anchoredSubBiasNanos = 0.0;

    // Latest coarse WGS-84 location for local tangent-plane ENU transformation
    private double approxLatDeg, approxLonDeg, approxAltM;

    // Live GnssStatus skyplot cache: "constellation:svid" -> [elDeg, azDeg, cn0]
    private final Map<String, double[]> skyplotMap = new HashMap<>();
    private final Map<String, String> previousCodes = new HashMap<>();
    private boolean receivedNavMessage = false;

    public AndroidGnssCollector(Context context, Listener listener) {
        this.context = context.getApplicationContext();
        this.listener = listener;
        this.locationManager = (LocationManager) this.context.getSystemService(Context.LOCATION_SERVICE);
        this.motion = new MotionSensors((SensorManager) this.context.getSystemService(Context.SENSOR_SERVICE),
                mainHandler, listener);
    }

    public BroadcastEphemeris getEphemeris() {
        return ephemeris;
    }

    public boolean isRunning() {
        return running;
    }

    public void start() { start(true); }

    public void start(boolean locationAllowed) {
        if (running) return;
        running = true;
        sessionStart = SystemClock.elapsedRealtimeNanos();
        hasClockAnchor = false;
        receivedNavMessage = false;
        skyplotMap.clear();
        previousCodes.clear();
        lastGps = lastNetwork = lastRaw = lastSkyplot = lastApprox = 0;
        approxLatDeg = approxLonDeg = approxAltM = 0;
        rawRegistered = gpsRegistered = networkRegistered = fullTrackingRequested = false;
        lastSummary = null;
        motion.start();
        if (locationAllowed && locationManager != null) {
            gpsRegistered = subscribe(LocationManager.GPS_PROVIDER, 1000);
            networkRegistered = subscribe(LocationManager.NETWORK_PROVIDER, 2000);
            try { locationManager.registerGnssStatusCallback(gnssStatusCallback, mainHandler); }
            catch (RuntimeException unavailable) {}
            if (Build.VERSION.SDK_INT >= 31) {
                try {
                    GnssMeasurementRequest req = new GnssMeasurementRequest.Builder()
                            .setFullTracking(true).build();
                    fullTrackingRequested = locationManager.registerGnssMeasurementsCallback(
                            req, context.getMainExecutor(), measCallback);
                    rawRegistered = fullTrackingRequested;
                } catch (RuntimeException unavailable) {}
            }
            if (!rawRegistered) {
                try { rawRegistered = locationManager.registerGnssMeasurementsCallback(measCallback, mainHandler); }
                catch (RuntimeException unavailable) {}
            }
            try { locationManager.registerGnssNavigationMessageCallback(navCallback, mainHandler); }
            catch (RuntimeException unavailable) {}
        }
        healthCheck.run();
    }

    private boolean subscribe(String provider, long intervalMs) {
        // Subscribe even if currently disabled so the provider can recover during this session.
        try {
            locationManager.requestLocationUpdates(provider, intervalMs, 0f, coarseLocListener, Looper.getMainLooper());
        } catch (RuntimeException unavailable) { return false; }
        try { acceptLocation(locationManager.getLastKnownLocation(provider), true); }
        catch (RuntimeException unavailable) {}
        return true;
    }

    private final Runnable healthCheck = new Runnable() {
        @Override public void run() {
            if (!running) return;
            String current = hardwareSummary();
            if (!current.equals(lastSummary)) {
                lastSummary = current;
                listener.onHardware(current);
            }
            if (running) mainHandler.postDelayed(this, 1000);
        }
    };

    private static String status(boolean registered, long last, long now) {
        return !registered ? "缺" : last > 0 && now - last < 4500000000L ? "✓" : "待";
    }

    public String hardwareSummary() {
        if (!running) return "未采集";
        long now = SystemClock.elapsedRealtimeNanos();
        return "原始GNSS" + status(rawRegistered, lastRaw, now)
                + (fullTrackingRequested ? "·已请求全跟踪" : "")
                + " GPS" + status(gpsRegistered, lastGps, now)
                + " 网络" + status(networkRegistered, lastNetwork, now)
                + "\n" + motion.summary(now);
    }

    /** Device axes, not image axes. ns must be on Android elapsedRealtimeNanos.
     * Uses magnetic north until an approximate location provides magnetic declination. */
    public double[] rayToEnu(long ns, double[] deviceRay) {
        return running ? motion.rayToEnu(ns, deviceRay) : null;
    }
    boolean hasTrueNorth() { return motion.hasTrueNorth(); }

    public void stop() {
        if (!running) return;
        running = false;
        mainHandler.removeCallbacks(healthCheck);
        motion.stop();
        if (locationManager != null) {
            try { locationManager.unregisterGnssMeasurementsCallback(measCallback); } catch (Throwable ignored) {}
            try { locationManager.unregisterGnssStatusCallback(gnssStatusCallback); } catch (Throwable ignored) {}
            try { locationManager.unregisterGnssNavigationMessageCallback(navCallback); } catch (Throwable ignored) {}
            try { locationManager.removeUpdates(coarseLocListener); } catch (Throwable ignored) {}
        }
    }

    private void acceptLocation(Location loc, boolean cached) {
        if (!running || loc == null || !loc.hasAccuracy() || !Float.isFinite(loc.getAccuracy())
                || loc.getAccuracy() <= 0 || !(Math.abs(loc.getLatitude()) <= 90)
                || !(Math.abs(loc.getLongitude()) <= 180)) return;
        long ns = loc.getElapsedRealtimeNanos();
        long age = SystemClock.elapsedRealtimeNanos() - ns;
        if (ns <= 0 || age < -20000000L || age > (cached ? 3600000000000L : 6000000000L)) return;
        boolean gps = LocationManager.GPS_PROVIDER.equals(loc.getProvider());
        if (!cached) {
            if (ns < sessionStart || ns <= (gps ? lastGps : lastNetwork)) return;
            if (gps) lastGps = ns;
            else lastNetwork = ns;
        }
        // A cached fix provides a local tangent plane and declination only, never a live update.
        if (loc.getAccuracy() <= 5000 && (gps || lastGps == 0 || ns - lastGps > 4000000000L)
                && (ns >= lastApprox || gps)) {
            lastApprox = ns;
            approxLatDeg = loc.getLatitude();
            approxLonDeg = loc.getLongitude();
            approxAltM = loc.hasAltitude() && Double.isFinite(loc.getAltitude()) ? loc.getAltitude() : 0;
            motion.setReference(approxLatDeg, approxLonDeg, approxAltM);
        }
        if (!cached) listener.onFix(new Location(loc));
    }

    private final LocationListener coarseLocListener = new LocationListener() {
        @Override public void onLocationChanged(Location location) { acceptLocation(location, false); }
        @Override public void onStatusChanged(String provider, int status, Bundle extras) {}
        @Override public void onProviderEnabled(String provider) {}
        @Override public void onProviderDisabled(String provider) {}
    };

    private final GnssStatus.Callback gnssStatusCallback = new GnssStatus.Callback() {
        @Override
        public void onSatelliteStatusChanged(GnssStatus status) {
            if (!running || status == null) return;
            skyplotMap.clear();
            lastSkyplot = SystemClock.elapsedRealtimeNanos();
            int n = status.getSatelliteCount();
            for (int i = 0; i < n; i++) {
                if (!(Math.abs(status.getElevationDegrees(i)) <= 90)
                        || !(status.getAzimuthDegrees(i) >= 0 && status.getAzimuthDegrees(i) <= 360)) continue;
                String k = status.getConstellationType(i) + ":" + status.getSvid(i);
                skyplotMap.put(k, new double[]{
                        status.getElevationDegrees(i),
                        status.getAzimuthDegrees(i),
                        status.getCn0DbHz(i)
                });
            }
        }
    };

    private final GnssNavigationMessage.Callback navCallback = new GnssNavigationMessage.Callback() {
        @Override
        public void onGnssNavigationMessageReceived(GnssNavigationMessage event) {
            if (!running || event == null) return;
            receivedNavMessage = true;
            if (event.getType() == GnssNavigationMessage.TYPE_GPS_L1CA) {
                ephemeris.ingestGpsL1CaSubframe(event.getSvid(), event.getSubmessageId(), event.getData());
            }
        }
    };

    private final GnssMeasurementsEvent.Callback measCallback = new GnssMeasurementsEvent.Callback() {
        @Override
        public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
            if (!running || event == null) return;
            GnssClock clock = event.getClock();
            if (clock == null || !clock.hasFullBiasNanos()) return;

            long now = SystemClock.elapsedRealtimeNanos();
            long elapsedNs = clock.hasElapsedRealtimeNanos() ? clock.getElapsedRealtimeNanos() : now;
            if (elapsedNs < sessionStart || elapsedNs <= lastRaw || now - elapsedNs > 3000000000L
                    || elapsedNs - now > 20000000L) return;
            lastRaw = elapsedNs;
            int disc = clock.getHardwareClockDiscontinuityCount();
            if (!hasClockAnchor || disc != anchoredDiscontinuityCount) {
                anchoredFullBiasNanos = clock.getFullBiasNanos();
                anchoredSubBiasNanos = clock.hasBiasNanos() ? clock.getBiasNanos() : 0.0;
                if (!Double.isFinite(anchoredSubBiasNanos)) return;
                anchoredDiscontinuityCount = disc;
                hasClockAnchor = true;
                previousCodes.clear();
            }

            long timeNanos = clock.getTimeNanos();

            // Continuous GPS time in nanoseconds & weekly TOW seconds
            long gpsTimeNanos = timeNanos - anchoredFullBiasNanos;
            long towNanos = Math.floorMod(gpsTimeNanos, RawGnssTypes.NANOS_PER_WEEK);
            double rxGpsTowSec = (towNanos - anchoredSubBiasNanos) * 1e-9;
            if (rxGpsTowSec < 0) rxGpsTowSec += 604800.0;
            if (rxGpsTowSec >= 604800) rxGpsTowSec -= 604800.0;

            boolean hasApproxLla = lastApprox > 0 && now - lastApprox < 30000000000L;
            boolean skyFresh = lastSkyplot > 0 && Math.abs(elapsedNs - lastSkyplot) < 5000000000L;
            Map<String, RawGnssTypes.SatObs> unique = new LinkedHashMap<>();
            Map<String, String> codes = new HashMap<>();
            List<Double> cn0Values = new ArrayList<>();
            int dualFreqCount = 0;
            int validCarrierCount = 0;
            int slipCount = 0;

            for (GnssMeasurement m : event.getMeasurements()) {
                // Explicit hardware flags are actionable. UNKNOWN still gets peer-residual checks.
                if (m.getMultipathIndicator() == GnssMeasurement.MULTIPATH_INDICATOR_DETECTED) continue;
                int constel = m.getConstellationType();
                double freqHz = m.hasCarrierFrequencyHz()
                        ? m.getCarrierFrequencyHz()
                        : (constel == RawGnssTypes.CONSTELLATION_BEIDOU ? 1561.098e6 : 1575.42e6);

                RawGnssTypes.SignalBand band = RawGnssTypes.SignalBand.classify(constel, freqHz);
                if (band == null) continue;

                int state = m.getState();
                boolean towDecoded = (state & (RawGnssTypes.STATE_TOW_DECODED | RawGnssTypes.STATE_TOW_KNOWN)) != 0;
                if (!towDecoded || (state & RawGnssTypes.STATE_CODE_LOCK) == 0) continue;

                long txNs = m.getReceivedSvTimeNanos();
                if (txNs < 0 || txNs >= RawGnssTypes.NANOS_PER_WEEK) continue;
                if (constel == RawGnssTypes.CONSTELLATION_BEIDOU) {
                    // Convert BDT TOW -> GPST TOW (+14s leap offset)
                    txNs = (txNs + RawGnssTypes.BDS_TO_GPS_LEAP_NANOS) % RawGnssTypes.NANOS_PER_WEEK;
                }

                double offsetNs = m.getTimeOffsetNanos();
                double travelSec = flightSeconds(towNanos, txNs, anchoredSubBiasNanos, offsetNs);
                if (!(travelSec >= 0.04 && travelSec <= 0.16) || Math.abs(offsetNs) > 100000000) continue;

                double rateSigma = m.getPseudorangeRateUncertaintyMetersPerSecond();
                double dopplerMps = RawGnssTypes.SatObs.checkedRateMps(
                        m.getPseudorangeRateMetersPerSecond(), rateSigma);
                if ((offsetNs != 0 && !Double.isFinite(dopplerMps))
                        || m.getReceivedSvTimeUncertaintyNanos() < 0) continue;
                // The transmitted epoch timestamp is common to all signals. Bring
                // measurements taken at individual time offsets back to that epoch.
                double shiftM = offsetNs == 0 ? 0 : dopplerMps * offsetNs * 1e-9;
                double shiftSigma = offsetNs == 0 ? 0 : rateSigma * Math.abs(offsetNs) * 1e-9;
                double pseudorangeM = travelSec * RawGnssTypes.SPEED_OF_LIGHT - shiftM;
                double prSigma = Math.max(0.5, m.getReceivedSvTimeUncertaintyNanos() * 1e-9 * RawGnssTypes.SPEED_OF_LIGHT);
                prSigma = Math.hypot(prSigma, shiftSigma);
                int adrState = m.getAccumulatedDeltaRangeState();
                double adrM = m.getAccumulatedDeltaRangeMeters();
                double adrSigma = m.getAccumulatedDeltaRangeUncertaintyMeters();
                if (!m.hasCarrierFrequencyHz() || !Double.isFinite(adrM) || Math.abs(adrM) <= 1e-6
                        || !(adrSigma > 0 && adrSigma < 0.2)) {
                    // Retain code positioning if ADR is invalid, never invent a phase.
                    adrState &= ~RawGnssTypes.ADR_STATE_VALID;
                    adrM = 0;
                    adrSigma = 1;
                } else {
                    adrM -= shiftM;
                    adrSigma = Math.hypot(Math.max(0.003, adrSigma), shiftSigma);
                }

                double cn0 = m.getCn0DbHz();
                if (Build.VERSION.SDK_INT >= 30 && m.hasBasebandCn0DbHz() && m.getBasebandCn0DbHz() > 0) {
                    cn0 = m.getBasebandCn0DbHz();
                }
                if (!(cn0 > 0 && cn0 <= 80)) continue;

                double[] sky = skyplotMap.get(constel + ":" + m.getSvid());
                if (!skyFresh || sky == null) continue;
                double elDeg = sky[0], azDeg = sky[1];

                boolean hasExactEcef = false;
                double sx = 0, sy = 0, sz = 0;
                BroadcastEphemeris.KeplerOrbit orb = ephemeris.getOrbit(constel, m.getSvid());
                double systemTxSec = m.getReceivedSvTimeNanos() * 1e-9;
                if (hasApproxLla && orb != null &&
                        Math.abs(Math.IEEEremainder(systemTxSec - orb.toeSec, 604800.0)) <= 7200) {
                    double[] ecef = orb.computeSatEcefAtTx(txNs * 1e-9, travelSec);
                    if (agreesWithSky(ecef, elDeg, azDeg)) {
                        hasExactEcef = true;
                        sx = ecef[0];
                        sy = ecef[1];
                        sz = ecef[2];
                    }
                }

                // The wire format has one channel per satellite and band. Keep a
                // stable tracking code when I/Q components are both reported.
                String key = band.label + ":" + m.getSvid();
                String code = String.valueOf(m.getCodeType());
                String prior = previousCodes.get(key);
                if (prior != null && !prior.equals(code)) adrState |= RawGnssTypes.ADR_STATE_RESET;
                RawGnssTypes.SatObs satObs = new RawGnssTypes.SatObs(
                        constel, m.getSvid(), band,
                        pseudorangeM, prSigma,
                        adrM, adrSigma, adrState,
                        dopplerMps, cn0, elDeg, azDeg,
                        hasExactEcef, sx, sy, sz);
                RawGnssTypes.SatObs existing = unique.get(key);
                if (existing != null) {
                    String chosen = codes.get(key);
                    if (code.equals(chosen) ? existing.cn0DbHz >= cn0 :
                            chosen.equals(prior) || (!code.equals(prior) && chosen.compareTo(code) < 0)) continue;
                }
                unique.put(key, satObs);
                codes.put(key, code);
            }
            previousCodes.putAll(codes);
            List<RawGnssTypes.SatObs> obsList = new ArrayList<>(unique.values());
            for (RawGnssTypes.SatObs satObs : obsList) {
                cn0Values.add(satObs.cn0DbHz);
                if (satObs.band.widebandLowMultipath) dualFreqCount++;
                if (satObs.isCarrierContinuous()) validCarrierCount++;
                if ((satObs.adrState & (RawGnssTypes.ADR_STATE_CYCLE_SLIP | RawGnssTypes.ADR_STATE_RESET)) != 0) {
                    slipCount++;
                }
            }

            cn0Values.sort(Collections.reverseOrder());
            double top4Cn0 = 0.0;
            int topK = Math.min(4, cn0Values.size());
            for (int i = 0; i < topK; i++) top4Cn0 += cn0Values.get(i);
            if (topK > 0) top4Cn0 /= topK;

            RawGnssTypes.GnssEpoch epoch = new RawGnssTypes.GnssEpoch(
                    ++epochSeq, rxGpsTowSec, elapsedNs, disc,
                    hasApproxLla, approxLatDeg, approxLonDeg, approxAltM,
                    obsList);

            RawGnssTypes.HardwareCapabilityReport report = buildCapabilityReport(
                    obsList.size(), dualFreqCount, validCarrierCount, slipCount, top4Cn0);

            listener.onEpoch(epoch, report);
        }
    };

    /** Android TimeOffsetNanos offsets reception, not transmission. Subtract
     * integers before converting to seconds to preserve sub-ns range precision. */
    static double flightSeconds(long rxNs, long txNs, double biasNs, double offsetNs) {
        long dtNs = rxNs - txNs;
        long week = RawGnssTypes.NANOS_PER_WEEK;
        if (dtNs < -week / 2) dtNs += week;
        if (dtNs > week / 2) dtNs -= week;
        return (dtNs - biasNs + offsetNs) * 1e-9;
    }

    private boolean agreesWithSky(double[] sat, double elevation, double azimuth) {
        double[] here = BroadcastEphemeris.llaToEcef(approxLatDeg, approxLonDeg, approxAltM);
        double[] v = BroadcastEphemeris.ecefDeltaToEnu(sat[0] - here[0], sat[1] - here[1],
                sat[2] - here[2], approxLatDeg, approxLonDeg);
        double length = Math.hypot(Math.hypot(v[0], v[1]), v[2]);
        double el = Math.toRadians(elevation), az = Math.toRadians(azimuth);
        double dot = Math.cos(el) * (v[0] * Math.sin(az) + v[1] * Math.cos(az)) + v[2] * Math.sin(el);
        return length > 1.0e7 && length < 5.0e7 && dot / length > Math.cos(Math.toRadians(2));
    }

    private RawGnssTypes.HardwareCapabilityReport buildCapabilityReport(
            int totalSignals, int dualFreqCount, int validCarrierCount, int slipCount, double top4Cn0) {
        int sdk = Build.VERSION.SDK_INT;
        boolean fullTrackApi = fullTrackingRequested;
        boolean hasDual = dualFreqCount > 0;
        boolean hasAdr = validCarrierCount >= 4;

        String tier;
        if (hasDual && hasAdr) {
            tier = "检测到 L5/B2a/E5a 和有效载波，精度取决于双机共视与标定";
        } else if (hasAdr) {
            tier = "检测到有效载波，等待双机共视与连续性检查";
        } else if (totalSignals > 0) {
            tier = "有效载波不足，使用伪距。可检查开发者选项中的全面 GNSS 测量";
        } else {
            tier = "等待有效星位与卫星时间，可移至户外开阔处";
        }

        return new RawGnssTypes.HardwareCapabilityReport(
                sdk, true, fullTrackApi, hasDual, hasAdr,
                receivedNavMessage || ephemeris.count() > 0,
                totalSignals, dualFreqCount, validCarrierCount, slipCount, top4Cn0, tier);
    }
}
