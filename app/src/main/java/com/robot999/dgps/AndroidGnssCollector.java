package com.robot999.dgps;

import android.annotation.SuppressLint;
import android.content.Context;
import android.hardware.*;
import android.location.*;
import android.os.*;
import java.util.*;
import java.util.concurrent.ConcurrentHashMap;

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
    }

    private final Context context;
    private final LocationManager locationManager;
    private final SensorManager sensorManager;
    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final BroadcastEphemeris ephemeris = new BroadcastEphemeris();
    private final Listener listener;

    private boolean running = false;
    private long epochSeq = 0;

    // Continuous clock anchor preventing FullBiasNanos jitter across epochs
    private boolean hasClockAnchor = false;
    private int anchoredDiscontinuityCount = Integer.MIN_VALUE;
    private long anchoredFullBiasNanos = 0L;
    private double anchoredSubBiasNanos = 0.0;

    // Latest coarse WGS-84 location for local tangent-plane ENU transformation
    private volatile boolean hasApproxLla = false;
    private volatile double approxLatDeg = 39.9847;
    private volatile double approxLonDeg = 116.3184;
    private volatile double approxAltM = 50.0;

    // Live GnssStatus skyplot cache: "constellation:svid" -> [elDeg, azDeg, cn0]
    private final Map<String, double[]> skyplotMap = new ConcurrentHashMap<>();
    private volatile boolean receivedNavMessage = false;

    // IMU rotation matrix & linear acceleration state
    private final float[] rotationMatrix = new float[]{1, 0, 0, 0, 1, 0, 0, 0, 1};
    private boolean hasRotationVector = false;
    private long lastAccelTimestampNs = 0L;

    public AndroidGnssCollector(Context context, Listener listener) {
        this.context = context.getApplicationContext();
        this.listener = listener;
        this.locationManager = (LocationManager) this.context.getSystemService(Context.LOCATION_SERVICE);
        this.sensorManager = (SensorManager) this.context.getSystemService(Context.SENSOR_SERVICE);
    }

    public BroadcastEphemeris getEphemeris() {
        return ephemeris;
    }

    public boolean isRunning() {
        return running;
    }

    public void start() {
        if (running || locationManager == null) return;
        running = true;
        hasClockAnchor = false;
        lastAccelTimestampNs = 0L;

        locationManager.registerGnssStatusCallback(gnssStatusCallback, mainHandler);

        if (Build.VERSION.SDK_INT >= 31) {
            GnssMeasurementRequest req = new GnssMeasurementRequest.Builder()
                    .setFullTracking(true)
                    .build();
            locationManager.registerGnssMeasurementsCallback(req, context.getMainExecutor(), measCallback);
        } else {
            locationManager.registerGnssMeasurementsCallback(measCallback, mainHandler);
        }

        try {
            locationManager.registerGnssNavigationMessageCallback(navCallback, mainHandler);
        } catch (Throwable ignored) {
            // Gracefully ignore OEM HALs that do not implement navigation message callbacks
        }

        try {
            if (locationManager.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
                Location last = locationManager.getLastKnownLocation(LocationManager.GPS_PROVIDER);
                if (last != null) updateApproxLocation(last);
                locationManager.requestLocationUpdates(
                        LocationManager.GPS_PROVIDER, 1000L, 0f, coarseLocListener, Looper.getMainLooper());
            }
        } catch (Throwable ignored) {}

        if (sensorManager != null) {
            Sensor rot = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
            Sensor linAcc = sensorManager.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION);
            if (rot != null) {
                sensorManager.registerListener(imuListener, rot, SensorManager.SENSOR_DELAY_GAME);
            }
            if (linAcc != null) {
                sensorManager.registerListener(imuListener, linAcc, SensorManager.SENSOR_DELAY_GAME);
            }
        }
    }

    public void stop() {
        if (!running) return;
        running = false;
        if (locationManager != null) {
            try { locationManager.unregisterGnssMeasurementsCallback(measCallback); } catch (Throwable ignored) {}
            try { locationManager.unregisterGnssStatusCallback(gnssStatusCallback); } catch (Throwable ignored) {}
            try { locationManager.unregisterGnssNavigationMessageCallback(navCallback); } catch (Throwable ignored) {}
            try { locationManager.removeUpdates(coarseLocListener); } catch (Throwable ignored) {}
        }
        if (sensorManager != null) {
            sensorManager.unregisterListener(imuListener);
        }
    }

    private void updateApproxLocation(Location loc) {
        if (loc == null) return;
        approxLatDeg = loc.getLatitude();
        approxLonDeg = loc.getLongitude();
        approxAltM = loc.hasAltitude() ? loc.getAltitude() : 50.0;
        hasApproxLla = true;
    }

    private final LocationListener coarseLocListener = new LocationListener() {
        @Override public void onLocationChanged(Location location) { updateApproxLocation(location); }
        @Override public void onStatusChanged(String provider, int status, Bundle extras) {}
        @Override public void onProviderEnabled(String provider) {}
        @Override public void onProviderDisabled(String provider) {}
    };

    private final GnssStatus.Callback gnssStatusCallback = new GnssStatus.Callback() {
        @Override
        public void onSatelliteStatusChanged(GnssStatus status) {
            int n = status.getSatelliteCount();
            for (int i = 0; i < n; i++) {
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
            receivedNavMessage = true;
            if (event.getType() == GnssNavigationMessage.TYPE_GPS_L1CA) {
                ephemeris.ingestGpsL1CaSubframe(event.getSvid(), event.getSubmessageId(), event.getData());
            }
        }
    };

    private final SensorEventListener imuListener = new SensorEventListener() {
        @Override
        public void onSensorChanged(SensorEvent event) {
            if (!running) return;
            if (event.sensor.getType() == Sensor.TYPE_ROTATION_VECTOR) {
                SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values);
                hasRotationVector = true;
            } else if (event.sensor.getType() == Sensor.TYPE_LINEAR_ACCELERATION && hasRotationVector) {
                if (lastAccelTimestampNs != 0L) {
                    double dt = (event.timestamp - lastAccelTimestampNs) * 1e-9;
                    if (dt > 0.002 && dt < 0.2) {
                        // Android SensorManager rotationMatrix transforms device body [x,y,z] -> world [East, North, Up]!
                        float bx = event.values[0], by = event.values[1], bz = event.values[2];
                        double axE = rotationMatrix[0] * bx + rotationMatrix[1] * by + rotationMatrix[2] * bz;
                        double ayN = rotationMatrix[3] * bx + rotationMatrix[4] * by + rotationMatrix[5] * bz;
                        double azU = rotationMatrix[6] * bx + rotationMatrix[7] * by + rotationMatrix[8] * bz;
                        if (Math.hypot(axE, ayN) < 12.0) {
                            listener.onImuLinearAccelEnu(axE, ayN, azU, dt);
                        }
                    }
                }
                lastAccelTimestampNs = event.timestamp;
            }
        }
        @Override public void onAccuracyChanged(Sensor sensor, int accuracy) {}
    };

    private final GnssMeasurementsEvent.Callback measCallback = new GnssMeasurementsEvent.Callback() {
        @Override
        public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
            if (!running || event == null) return;
            GnssClock clock = event.getClock();
            if (clock == null || !clock.hasFullBiasNanos()) return;

            int disc = clock.getHardwareClockDiscontinuityCount();
            if (!hasClockAnchor || disc != anchoredDiscontinuityCount) {
                anchoredFullBiasNanos = clock.getFullBiasNanos();
                anchoredSubBiasNanos = clock.hasBiasNanos() ? clock.getBiasNanos() : 0.0;
                anchoredDiscontinuityCount = disc;
                hasClockAnchor = true;
            }

            long timeNanos = clock.getTimeNanos();
            long elapsedNs = clock.hasElapsedRealtimeNanos()
                    ? clock.getElapsedRealtimeNanos()
                    : SystemClock.elapsedRealtimeNanos();

            // Continuous GPS time in nanoseconds & weekly TOW seconds
            long gpsTimeNanos = timeNanos - anchoredFullBiasNanos;
            long towNanos = Math.floorMod(gpsTimeNanos, RawGnssTypes.NANOS_PER_WEEK);
            double rxGpsTowSec = (towNanos - anchoredSubBiasNanos) * 1e-9;
            if (rxGpsTowSec < 0) rxGpsTowSec += 604800.0;

            List<RawGnssTypes.SatObs> obsList = new ArrayList<>();
            List<Double> cn0Values = new ArrayList<>();
            int dualFreqCount = 0;
            int validCarrierCount = 0;
            int slipCount = 0;

            for (GnssMeasurement m : event.getMeasurements()) {
                int constel = m.getConstellationType();
                double freqHz = m.hasCarrierFrequencyHz()
                        ? m.getCarrierFrequencyHz()
                        : (constel == RawGnssTypes.CONSTELLATION_BEIDOU ? 1561.098e6 : 1575.42e6);

                RawGnssTypes.SignalBand band = RawGnssTypes.SignalBand.classify(constel, freqHz);
                if (band == null) continue;

                int state = m.getState();
                boolean towDecoded = (state & (RawGnssTypes.STATE_TOW_DECODED | RawGnssTypes.STATE_TOW_KNOWN)) != 0;
                if (!towDecoded || (state & RawGnssTypes.STATE_CODE_LOCK) == 0) continue;

                double txTowSec = (m.getReceivedSvTimeNanos() + m.getTimeOffsetNanos()) * 1e-9;
                if (constel == RawGnssTypes.CONSTELLATION_BEIDOU) {
                    // Convert BDT TOW -> GPST TOW (+14s leap offset)
                    txTowSec += 14.0;
                    if (txTowSec >= 604800.0) txTowSec -= 604800.0;
                }

                double travelSec = rxGpsTowSec - txTowSec;
                if (travelSec > 302400.0) travelSec -= 604800.0;
                if (travelSec < -302400.0) travelSec += 604800.0;
                if (travelSec < 0.04 || travelSec > 0.16) continue; // Sanity gate: ~12,000 to 48,000 km range

                double pseudorangeM = travelSec * RawGnssTypes.SPEED_OF_LIGHT;
                double prSigma = Math.max(0.5, m.getReceivedSvTimeUncertaintyNanos() * 1e-9 * RawGnssTypes.SPEED_OF_LIGHT);
                int adrState = m.getAccumulatedDeltaRangeState();
                double adrM = m.getAccumulatedDeltaRangeMeters();
                double adrSigma = Math.max(0.003, m.getAccumulatedDeltaRangeUncertaintyMeters());
                double dopplerMps = m.getPseudorangeRateMetersPerSecond();

                double cn0 = m.getCn0DbHz();
                if (Build.VERSION.SDK_INT >= 30 && m.hasBasebandCn0DbHz()) {
                    cn0 = m.getBasebandCn0DbHz();
                }

                double[] sky = skyplotMap.get(constel + ":" + m.getSvid());
                double elDeg = (sky != null) ? sky[0] : 35.0;
                double azDeg = (sky != null) ? sky[1] : 0.0;

                boolean hasExactEcef = false;
                double sx = 0, sy = 0, sz = 0;
                BroadcastEphemeris.KeplerOrbit orb = ephemeris.getOrbit(constel, m.getSvid());
                if (orb != null) {
                    double[] ecef = orb.computeSatEcefAtTx(txTowSec, travelSec);
                    hasExactEcef = true;
                    sx = ecef[0];
                    sy = ecef[1];
                    sz = ecef[2];
                }

                RawGnssTypes.SatObs satObs = new RawGnssTypes.SatObs(
                        constel, m.getSvid(), band,
                        pseudorangeM, prSigma,
                        adrM, adrSigma, adrState,
                        dopplerMps, cn0, elDeg, azDeg,
                        hasExactEcef, sx, sy, sz);
                obsList.add(satObs);
                cn0Values.add(cn0);

                if (band.widebandLowMultipath) dualFreqCount++;
                if (satObs.isCarrierContinuous()) validCarrierCount++;
                if ((adrState & (RawGnssTypes.ADR_STATE_CYCLE_SLIP | RawGnssTypes.ADR_STATE_RESET)) != 0) {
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

            mainHandler.post(() -> listener.onEpoch(epoch, report));
        }
    };

    private RawGnssTypes.HardwareCapabilityReport buildCapabilityReport(
            int totalSignals, int dualFreqCount, int validCarrierCount, int slipCount, double top4Cn0) {
        int sdk = Build.VERSION.SDK_INT;
        boolean fullTrackApi = sdk >= 31;
        boolean hasDual = dualFreqCount > 0;
        boolean hasAdr = validCarrierCount >= 4;

        String tier;
        if (hasDual && hasAdr) {
            tier = "S/A级 高精双频连续载波机型（支持厘米~分米级双差载波+TDCP定位）";
        } else if (hasAdr) {
            tier = "B级 单频连续载波机型（支持分米~亚米级载波平滑定位）";
        } else if (totalSignals > 0) {
            tier = "C级 仅伪距机型或省电占空比未关闭（请在开发者选项开启“强制进行全面GNSS测量”）";
        } else {
            tier = "正在搜星中，请移至户外开阔天空下测试...";
        }

        return new RawGnssTypes.HardwareCapabilityReport(
                sdk, true, fullTrackApi, hasDual, hasAdr,
                receivedNavMessage || ephemeris.count() > 0,
                totalSignals, dualFreqCount, validCarrierCount, slipCount, top4Cn0, tier);
    }
}
