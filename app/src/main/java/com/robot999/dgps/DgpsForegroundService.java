package com.robot999.dgps;

import android.app.*;
import android.content.*;
import android.content.pm.ServiceInfo;
import android.os.*;

/**
 * Android 10+ (API 29 ~ 35) Foreground Location Service + Partial WakeLock.
 *
 * Prevents OEM battery managers from throttling GnssMeasurementsEvent into 1-second duty cycling
 * when the Base Station phone sits unattended on a tripod or Rover phone runs on 999ROBOT mast.
 */
public final class DgpsForegroundService extends Service {
    private static final String CHANNEL_ID = "dgps_tracking_channel";
    private static final int NOTIF_ID = 99901;

    private PowerManager.WakeLock wakeLock;

    @Override
    public void onCreate() {
        super.onCreate();
        NotificationManager nm = (NotificationManager) getSystemService(Context.NOTIFICATION_SERVICE);
        if (nm != null) {
            NotificationChannel ch = new NotificationChannel(
                    CHANNEL_ID, "999ROBOT 连续载波差分定位", NotificationManager.IMPORTANCE_LOW);
            ch.setDescription("保持双频原始 GNSS 连续载波相位跟踪与 UDP 差分链路不休眠");
            nm.createNotificationChannel(ch);
        }

        PowerManager pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
        if (pm != null) {
            wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "999robot:dgps_carrier_lock");
            wakeLock.setReferenceCounted(false);
            wakeLock.acquire(6 * 3600 * 1000L); // up to 6 hours continuous outdoor operation
        }
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        String mode = (intent != null && intent.hasExtra("mode")) ? intent.getStringExtra("mode") : "双频载波跟踪中";
        Intent launch = new Intent(this, MainActivity.class);
        int piFlags = PendingIntent.FLAG_UPDATE_CURRENT | PendingIntent.FLAG_IMMUTABLE;
        PendingIntent pi = PendingIntent.getActivity(this, 0, launch, piFlags);

        Notification notif = new Notification.Builder(this, CHANNEL_ID)
                .setContentTitle("999ROBOT 双手机差分定位")
                .setContentText(mode + " · 多源观测采集中")
                .setSmallIcon(R.drawable.ic_satellite)
                .setContentIntent(pi)
                .setOngoing(true)
                .build();

        startForeground(NOTIF_ID, notif, ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION);
        return START_NOT_STICKY;
    }

    @Override
    public void onDestroy() {
        if (wakeLock != null && wakeLock.isHeld()) {
            try { wakeLock.release(); } catch (Throwable ignored) {}
        }
        stopForeground(true);
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) {
        return null;
    }
}
