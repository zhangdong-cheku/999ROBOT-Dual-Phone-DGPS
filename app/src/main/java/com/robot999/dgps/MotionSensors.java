package com.robot999.dgps;

import android.hardware.*;
import android.os.Handler;
import android.os.SystemClock;
import java.util.Arrays;

/** All callbacks are on the collector's main looper. Times use elapsedRealtimeNanos. */
final class MotionSensors implements SensorEventListener {
    private final SensorManager manager;
    private final AndroidGnssCollector.Listener listener;
    private final Handler handler;
    private final boolean[] registered = new boolean[32];
    private final long[] last = new long[registered.length];
    private final float[] rv = new float[9], fallback = new float[9];
    private final float[] magnet = new float[3], gyro = new float[3];
    private final float[] gravity = new float[3], lowPass = new float[3];
    private final Attitudes history = new Attitudes();
    private final MotionIntegrity.QuietWindow quietWindow = new MotionIntegrity.QuietWindow();
    private final MotionIntegrity.MagneticGate fieldGate = new MotionIntegrity.MagneticGate();
    private final MotionIntegrity.PressureGate pressureGate = new MotionIntegrity.PressureGate();

    private boolean rvGood, gyroGood;
    private long accelStart, lastMotion;
    private double declination = Double.NaN;
    private String attitude = "待姿态";

    MotionSensors(SensorManager manager, Handler handler, AndroidGnssCollector.Listener listener) {
        this.manager = manager;
        this.handler = handler;
        this.listener = listener;
    }

    void start() {
        Arrays.fill(last, 0);
        Arrays.fill(registered, false);
        history.clear();
        quietWindow.clear();
        fieldGate.clear();
        pressureGate.clear();
        rvGood = gyroGood = false;
        accelStart = lastMotion = 0;
        declination = Double.NaN;
        attitude = "待姿态";
        // Register alternatives together. A sensor may be advertised but never emit,
        // or stop emitting while the phone is locked. Never integrate two accel feeds.
        register(Sensor.TYPE_ROTATION_VECTOR, 20000);
        register(Sensor.TYPE_GYROSCOPE, 20000);
        register(Sensor.TYPE_LINEAR_ACCELERATION, 20000);
        register(Sensor.TYPE_ACCELEROMETER, 20000);
        register(Sensor.TYPE_GRAVITY, 20000);
        register(Sensor.TYPE_MAGNETIC_FIELD, 50000);
        register(Sensor.TYPE_PRESSURE, 100000);
    }

    private void register(int type, int periodUs) {
        if (manager == null) return;
        try {
            Sensor sensor = manager.getDefaultSensor(type);
            registered[type] = sensor != null && manager.registerListener(this, sensor, periodUs, handler);
        } catch (RuntimeException unavailable) {
            registered[type] = false;
        }
    }

    void stop() {
        Arrays.fill(registered, false);
        Arrays.fill(last, 0);
        history.clear();
        if (manager != null) {
            try { manager.unregisterListener(this); } catch (RuntimeException ignored) {}
        }
    }

    void setReference(double lat, double lon, double altitude) {
        GeomagneticField field = new GeomagneticField((float) lat, (float) lon,
                (float) altitude, System.currentTimeMillis());
        double angle = Math.toRadians(field.getDeclination());
        if (Double.isFinite(angle)) {
            declination = angle;
            fieldGate.model(field.getFieldStrength() * 1e-3, field.getInclination()); // nT -> μT
        }
    }

    private String status(int type, long now) {
        if (type == Sensor.TYPE_MAGNETIC_FIELD && recent(type, now, 250000000L)
                && !fieldGate.ready()) return "待验";
        return !registered[type] ? "缺" : recent(type, now, 2000000000L) ? "✓" : "待";
    }

    boolean hasTrueNorth() { return Double.isFinite(declination); }

    String summary(long now) {
        String source = history.hasRecentPose(now) ? attitude +
                (Double.isFinite(declination) ? "·真北" : "·磁北") : "姿态不可用";
        return source + " 旋转" + status(Sensor.TYPE_ROTATION_VECTOR, now)
                + " 磁" + status(Sensor.TYPE_MAGNETIC_FIELD, now)
                + " 陀螺" + status(Sensor.TYPE_GYROSCOPE, now)
                + " 线加" + status(Sensor.TYPE_LINEAR_ACCELERATION, now)
                + " 加计" + status(Sensor.TYPE_ACCELEROMETER, now)
                + " 重力" + status(Sensor.TYPE_GRAVITY, now)
                + " 气压" + status(Sensor.TYPE_PRESSURE, now);
    }

    private boolean recent(int type, long ns, long maxAge) {
        return last[type] != 0 && Math.abs(ns - last[type]) <= maxAge;
    }

    private static double norm(float[] v) {
        return Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    }

    private float[] currentGravity(long ns) {
        float[] g;
        if (recent(Sensor.TYPE_GRAVITY, ns, 120000000L)) g = gravity;
        else if (recent(Sensor.TYPE_ACCELEROMETER, ns, 120000000L)
                && ns - accelStart > 500000000L) g = lowPass;
        else return null;
        return Math.abs(norm(g) - SensorManager.GRAVITY_EARTH) < 0.9 ? g : null;
    }

    private boolean rotationUsable(long ns) {
        return rvGood && recent(Sensor.TYPE_ROTATION_VECTOR, ns, 100000000L);
    }

    private void recordPose(long ns) {
        boolean fieldFresh = recent(Sensor.TYPE_MAGNETIC_FIELD, ns, 250000000L);
        float[] rotation = null;
        // Reject magnetic interference from the drive motors even if the virtual
        // rotation sensor continues reporting its previous high accuracy.
        // A stale rejected measurement must not silently restore the yaw.
        // A phone that exposes only a rotation vector can still use that feed.
        if (last[Sensor.TYPE_MAGNETIC_FIELD] == 0 || fieldGate.ready()) {
            if (rotationUsable(ns)) {
                rotation = rv;
                attitude = "旋转向量";
            } else if (fieldFresh) {
                float[] g = currentGravity(ns);
                if (g != null && SensorManager.getRotationMatrix(fallback, null, g, magnet)) {
                    rotation = fallback;
                    attitude = "重力+磁";
                }
            }
        }
        history.add(ns, rotation, Double.isFinite(declination) ? declination : 0.0);
    }

    @Override public void onSensorChanged(SensorEvent event) {
        int type = event.sensor.getType();
        long ns = event.timestamp;
        long age = SystemClock.elapsedRealtimeNanos() - ns;
        if (type < 0 || type >= registered.length || !registered[type] ||
                ns <= last[type] || age > 500000000L || age < -20000000L) return;
        float[] v = event.values;
        if (type == Sensor.TYPE_PRESSURE) {
            if (v.length == 0) return;
            double filtered = pressureGate.accept(ns, v[0]);
            if (Double.isFinite(filtered)) {
                last[type] = ns;
                listener.onPressure(ns, filtered);
            }
            return;
        }
        if (v.length < 3 || !Double.isFinite(norm(v))) return;
        long previous = last[type];
        last[type] = ns;
        switch (type) {
            case Sensor.TYPE_GYROSCOPE:
                gyroGood = norm(v) <= 25 && event.accuracy != SensorManager.SENSOR_STATUS_UNRELIABLE;
                System.arraycopy(v, 0, gyro, 0, 3);
                break;
            case Sensor.TYPE_ROTATION_VECTOR:
                rvGood = event.accuracy >= SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM
                        && (v.length < 5 || (Float.isFinite(v[4]) && v[4] <= 0.35f))
                        && (v.length < 4 || Math.abs(Math.hypot(norm(v), v[3]) - 1) < 0.02);
                if (rvGood) SensorManager.getRotationMatrixFromVector(rv, v);
                recordPose(ns);
                break;
            case Sensor.TYPE_MAGNETIC_FIELD:
                System.arraycopy(v, 0, magnet, 0, 3);
                float[] up = currentGravity(ns);
                if (up == null && rotationUsable(ns)) up = rv;
                fieldGate.accept(ns, event.accuracy >= SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM,
                        magnet, up, up == rv ? 6 : 0);
                recordPose(ns);
                break;
            case Sensor.TYPE_GRAVITY:
                System.arraycopy(v, 0, gravity, 0, 3);
                if (!rotationUsable(ns)) recordPose(ns);
                break;
            case Sensor.TYPE_ACCELEROMETER:
                if (previous == 0 || ns - previous > 200000000L) {
                    accelStart = ns;
                    System.arraycopy(v, 0, lowPass, 0, 3);
                } else {
                    double alpha = 1 - Math.exp(-(ns - previous) * 1e-9 / 0.65);
                    for (int i = 0; i < 3; i++) lowPass[i] += alpha * (v[i] - lowPass[i]);
                }
                if (!rotationUsable(ns)) recordPose(ns);
                if (recent(Sensor.TYPE_LINEAR_ACCELERATION, ns, 200000000L)) break;
                if (rotationUsable(ns) && !recent(Sensor.TYPE_GRAVITY, ns, 120000000L)) {
                    double g = SensorManager.GRAVITY_EARTH;
                    motion(ns, v[0] - rv[6] * g, v[1] - rv[7] * g, v[2] - rv[8] * g);
                } else {
                    float[] g = currentGravity(ns);
                    if (g != null) motion(ns, v[0] - g[0], v[1] - g[1], v[2] - g[2]);
                }
                break;
            case Sensor.TYPE_LINEAR_ACCELERATION:
                motion(ns, v[0], v[1], v[2]);
                break;
        }
    }

    private void motion(long ns, double x, double y, double z) {
        if (ns <= lastMotion) return;
        double dt = (ns - lastMotion) * 1e-9;
        lastMotion = ns;
        double a = Math.sqrt(x * x + y * y + z * z);
        if (dt > 0.2 || !Double.isFinite(a) || a > 12) {
            quietWindow.clear();
            return;
        }
        boolean hasGyro = gyroGood && recent(Sensor.TYPE_GYROSCOPE, ns, 100000000L);
        // This is evidence of low vibration only. Constant velocity is unobservable
        // to inertial sensors. Never set v=0 without independent corroboration.
        boolean quiet = quietWindow.accept(ns, a, hasGyro ? norm(gyro) : Double.NaN);
        double turn = Double.NaN;
        if (hasGyro) {
            if (rotationUsable(ns)) turn = rv[6] * gyro[0] + rv[7] * gyro[1] + rv[8] * gyro[2];
            else {
                float[] g = currentGravity(ns);
                if (g != null) turn = (g[0] * gyro[0] + g[1] * gyro[1] + g[2] * gyro[2]) / norm(g);
            }
        }
        double[] r = history.nearest(ns);
        if (r == null) {
            listener.onMotion(ns, Double.NaN, Double.NaN, Double.NaN, dt, quiet, turn);
        } else {
            listener.onMotion(ns, r[0]*x + r[1]*y + r[2]*z, r[3]*x + r[4]*y + r[5]*z,
                    r[6]*x + r[7]*y + r[8]*z, dt, quiet, turn);
        }
    }

    @Override public void onAccuracyChanged(Sensor sensor, int accuracy) {}

    double[] rayToEnu(long ns, double[] deviceRay) {
        return history.ray(ns, deviceRay);
    }

    /** Camera images may arrive after the motion samples. Keep invalid records too,
     * so a previously good attitude cannot mask a magnetic disturbance. */
    static final class Attitudes {
        private final long[] times = new long[192];
        private final double[][] poses = new double[times.length][9];
        private int next;

        void clear() { Arrays.fill(times, 0); next = 0; }

        void add(long ns, float[] r, double declinationRad) {
            times[next] = ns;
            double[] pose = poses[next];
            next = (next + 1) % times.length;
            if (r == null) {
                pose[0] = Double.NaN;
                return;
            }
            // Positive declination places magnetic north east of true north.
            double c = Math.cos(declinationRad), s = Math.sin(declinationRad);
            for (int i = 0; i < 3; i++) {
                pose[i] = c * r[i] + s * r[3+i];
                pose[3+i] = -s * r[i] + c * r[3+i];
                pose[6+i] = r[6+i];
            }
        }

        boolean hasRecentPose(long ns) { return nearest(ns) != null; }

        double[] nearest(long ns) {
            long best = 100000001L;
            double[] match = null;
            for (int i = 0; i < times.length; i++) {
                int j = (next + times.length - 1 - i) % times.length;
                if (times[j] == 0) break;
                long delta = Math.abs(ns - times[j]);
                if (delta < best) {
                    best = delta;
                    match = poses[j];
                }
            }
            return match != null && Double.isFinite(match[0]) ? match : null;
        }

        double[] ray(long ns, double[] v) {
            if (v == null || v.length != 3 || ns <= 0) return null;
            double[] r = nearest(ns);
            if (r == null) return null;
            double[] result = new double[3];
            for (int row = 0; row < 3; row++)
                for (int col = 0; col < 3; col++) result[row] += r[3*row+col] * v[col];
            double n = Math.hypot(Math.hypot(result[0], result[1]), result[2]);
            if (!Double.isFinite(n) || n < 1e-9) return null;
            for (int i = 0; i < 3; i++) result[i] /= n;
            return result;
        }
    }
}
