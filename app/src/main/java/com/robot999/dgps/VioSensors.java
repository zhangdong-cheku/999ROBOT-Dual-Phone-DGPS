package com.robot999.dgps;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.SystemClock;

/** Independent 100 Hz IMU session, never fed into the GNSS fusion listener. */
final class VioSensors {
    private final SensorManager manager;
    private volatile Session current;

    VioSensors(Context ctx) {
        manager=ctx.getApplicationContext().getSystemService(SensorManager.class);
    }

    synchronized boolean start() {
        if (current!=null) return true;
        if (manager==null) return false;
        Session s=new Session();
        boolean ready=false;
        try {
            Sensor accel=manager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
            Sensor gyro=manager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
            if (accel==null || gyro==null) return false;
            s.thread.start();
            Handler h=new Handler(s.thread.getLooper());
            if (!manager.registerListener(s,accel,10_000,0,h)
                    || !manager.registerListener(s,gyro,10_000,0,h)) return false;
            current=s;
            ready=true;
            return true;
        } catch (RuntimeException unavailable) {
            return false;
        } finally {
            if (!ready && s.thread.isAlive()) close(s);
        }
    }

    synchronized void stop() {
        Session s=current;
        current=null;
        if (s!=null) close(s);
    }

    private void close(Session s) {
        try { manager.unregisterListener(s); }
        catch (RuntimeException ignored) { /* Sensor service may already be gone. */ }
        finally { s.thread.quitSafely(); }
    }

    VioImu.Pose pose(long cameraElapsedNs) {
        Session s=current;
        if (s==null) return null;
        long age=SystemClock.elapsedRealtimeNanos()-cameraElapsedNs;
        if (age<0 || age>500_000_000L) return null;
        VioImu.Pose p=s.imu.pose(cameraElapsedNs);
        return s==current?p:null;
    }

    // Distinct listener and integration state per start, so late old callbacks
    // cannot enter the new track when the activity rapidly pauses and resumes.
    private final class Session implements SensorEventListener {
        final HandlerThread thread=new HandlerThread("dgps-vio-imu");
        final VioImu imu=new VioImu();

        @Override public void onSensorChanged(SensorEvent e) {
            if (current!=this || e.values.length<3) return;
            long t=e.timestamp, age=SystemClock.elapsedRealtimeNanos()-t;
            if (age>250_000_000L || age < -20_000_000L) return;
            float[] a=e.values;
            if (e.sensor.getType()==Sensor.TYPE_ACCELEROMETER) imu.accel(t,a[0],a[1],a[2]);
            else if (e.sensor.getType()==Sensor.TYPE_GYROSCOPE) imu.gyro(t,a[0],a[1],a[2]);
        }
        @Override public void onAccuracyChanged(Sensor sensor,int accuracy) {}
    }
}
