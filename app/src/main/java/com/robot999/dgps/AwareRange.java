package com.robot999.dgps;

import android.Manifest;
import android.annotation.SuppressLint;
import android.content.Context;
import android.content.pm.PackageManager;
import android.net.wifi.aware.*;
import android.net.wifi.rtt.*;
import android.os.Build;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;

import java.nio.ByteBuffer;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Android 10+ Wi-Fi Aware peer discovery + direct phone-to-phone Wi-Fi RTT.
 * The nonce comes from the Base UDP heartbeat. It separates sessions, not identities.
 * Base publishes with ranging enabled; only Rover issues bursts and consumes distances.
 */
@SuppressLint("MissingPermission")
final class AwareRange {
    private final Context app;
    private final boolean base;
    private final RadioSink sink;
    private final String service;
    private final byte[] nonce;
    private final Handler main = new Handler(Looper.getMainLooper());
    // Separate from the framework callback handler so late successful attaches can be closed.
    private final Handler timers = new Handler(Looper.getMainLooper());
    private WifiAwareManager aware;
    private WifiRttManager rtt;
    private boolean running;
    private Attempt attempt;
    private long lastStampMs;

    AwareRange(Context context, boolean base, long baseSession, RadioSink sink) {
        app = context.getApplicationContext();
        this.base = base;
        this.sink = sink;
        service = "robot999-dgps-" + Long.toHexString(baseSession);
        nonce = ByteBuffer.allocate(8).putLong(baseSession).array();
    }

    void start() {
        if (Looper.myLooper() != Looper.getMainLooper()) { main.post(this::start); return; }
        if (running) return;
        PackageManager pm = app.getPackageManager();
        if (!pm.hasSystemFeature(PackageManager.FEATURE_WIFI_AWARE) ||
                !pm.hasSystemFeature(PackageManager.FEATURE_WIFI_RTT)) {
            sink.status("本机缺少 Wi-Fi Aware 或 RTT");
            return;
        }
        running = true;
        connect();
    }

    void stop() {
        if (Looper.myLooper() != Looper.getMainLooper()) { main.post(this::stop); return; }
        running = false;
        release();
    }

    private void release() {
        timers.removeCallbacksAndMessages(null);
        Attempt old = attempt;
        attempt = null;
        if (old != null) {
            close(old.discovery);
            close(old.session);
        }
    }

    private static void close(AutoCloseable resource) {
        if (resource != null) {
            try { resource.close(); } catch (Exception ignored) { /* HAL already closed */ }
        }
    }

    private void retry(String reason) {
        release();
        if (!running) return;
        timers.postDelayed(this::connect, 6000);
        sink.status("RTT · " + reason + "，稍后重试");
    }

    private boolean allowed(String permission) {
        return app.checkSelfPermission(permission) == PackageManager.PERMISSION_GRANTED;
    }

    private void connect() {
        if (!running) return;
        if (!allowed(Manifest.permission.ACCESS_FINE_LOCATION) ||
                (Build.VERSION.SDK_INT >= 33 && !allowed(Manifest.permission.NEARBY_WIFI_DEVICES))) {
            retry("需精确位置和附近设备权限");
            return;
        }
        try {
            aware = app.getSystemService(WifiAwareManager.class);
            rtt = app.getSystemService(WifiRttManager.class);
            if (aware == null || rtt == null || !aware.isAvailable() || !rtt.isAvailable()) {
                retry("暂不可用，检查 Wi-Fi、定位或热点冲突");
                return;
            }
            attempt = new Attempt();
            aware.attach(attempt, main);
            timers.postDelayed(attempt::check, 4000);
        } catch (RuntimeException e) { retry("系统无法启动 Aware"); }
    }

    /** Each attach owns its callbacks. A late callback can never reuse a new peer or a new mode. */
    private final class Attempt extends AttachCallback {
        private final long started = SystemClock.elapsedRealtime();
        private WifiAwareSession session;
        private DiscoverySession discovery;
        private PeerHandle peer;
        private int failures;
        private final Runnable timeout = () -> { if (attempt == this) retry("请求超时"); };

        private void check() {
            if (attempt != this) return;
            long elapsed = SystemClock.elapsedRealtime() - started;
            try {
                if (!aware.isAvailable() || !rtt.isAvailable()) { retry("无线服务中断"); return; }
            } catch (RuntimeException e) { retry("无法读取无线状态"); return; }
            if (discovery == null && elapsed >= 12000) { retry("发现服务启动超时"); return; }
            if (!base && peer == null && elapsed >= 32000) { retry("没有发现本次基站"); return; }
            timers.postDelayed(this::check, 4000);
        }

        @Override public void onAttachFailed() { if (attempt == this) retry("接入失败"); }
        @Override public void onAwareSessionTerminated() { if (attempt == this) retry("连接中断"); }
        @Override public void onAttached(WifiAwareSession s) {
            if (attempt != this) { close(s); return; }
            session = s;
            try {
                if (base) {
                    PublishConfig cfg = new PublishConfig.Builder().setServiceName(service)
                            .setServiceSpecificInfo(nonce).setPublishType(PublishConfig.PUBLISH_TYPE_UNSOLICITED)
                            .setRangingEnabled(true).build();
                    session.publish(cfg, events, main);
                } else {
                    // A distance constraint enables ranging on the subscriber side too.
                    SubscribeConfig cfg = new SubscribeConfig.Builder().setServiceName(service)
                            .setSubscribeType(SubscribeConfig.SUBSCRIBE_TYPE_PASSIVE).setMaxDistanceMm(100000).build();
                    session.subscribe(cfg, events, main);
                }
            } catch (RuntimeException e) { retry("发布或订阅失败"); }
        }

        private final DiscoverySessionCallback events = new DiscoverySessionCallback() {
            @Override public void onPublishStarted(PublishDiscoverySession s) { opened(s); }
            @Override public void onSubscribeStarted(SubscribeDiscoverySession s) { opened(s); }
            private void opened(DiscoverySession s) {
                if (attempt != Attempt.this) { close(s); return; }
                discovery = s;
                sink.status(base ? "RTT · 已发布基站测距服务" : "RTT · 正在匹配基站");
            }
            @Override public void onSessionConfigFailed() { if (attempt == Attempt.this) retry("硬件配置失败"); }
            @Override public void onSessionTerminated() { if (attempt == Attempt.this) retry("发现服务终止"); }
            @Override public void onServiceLost(PeerHandle p, int reason) {
                if (attempt == Attempt.this && peer != null && peer.equals(p)) retry("基站离开");
            }
            @Override public void onServiceDiscovered(PeerHandle p, byte[] info, List<byte[]> filter) {
                found(p, info);
            }
            @Override public void onServiceDiscoveredWithinRange(PeerHandle p, byte[] info, List<byte[]> filter, int mm) {
                // Discovery has no measurement timestamp or uncertainty. Request a fresh RTT burst.
                found(p, info);
            }
            private void found(PeerHandle p, byte[] info) {
                if (attempt != Attempt.this || base || p == null || peer != null || !Arrays.equals(info, nonce)) return;
                peer = p;
                request();
            }
        };

        private void request() {
            if (attempt != this || peer == null) return;
            try {
                RangingRequest req = new RangingRequest.Builder().addWifiAwarePeer(peer).build();
                timers.postDelayed(timeout, 3500);
                rtt.startRanging(req, app.getMainExecutor(), new RangingResultCallback() {
                    @Override public void onRangingFailure(int status) { complete(null); }
                    @Override public void onRangingResults(List<RangingResult> results) { complete(results); }
                });
            } catch (RuntimeException e) { retry("测距请求被系统拒绝"); }
        }

        private void complete(List<RangingResult> results) {
            if (attempt != this) return;
            timers.removeCallbacks(timeout);
            if (results != null) for (RangingResult result : results) {
                if (result.getStatus() != RangingResult.STATUS_SUCCESS || !peer.equals(result.getPeerHandle())) continue;
                long stamp = result.getRangingTimestampMillis();
                long age = SystemClock.elapsedRealtime() - stamp;
                double meters = .001 * result.getDistanceMm();
                double scatter = .001 * result.getDistanceStdDevMm();
                int n = result.getNumSuccessfulMeasurements();
                if (age < 0 || age > 750 || stamp <= lastStampMs || n < 2 ||
                        meters < .10 || meters > 100 || scatter < 0 || scatter > 3) continue;
                // Multipath and antenna delay remain even when a burst reports almost no scatter.
                double sigma = Math.hypot(.8 + .025 * meters, scatter);
                if (n < 4 || result.getRssi() < -78) sigma *= 1.6;
                lastStampMs = stamp;
                failures = 0;
                timers.postDelayed(this::request, 1000);
                sink.status(String.format(Locale.US, "Wi-Fi RTT · %.2f m ±%.2f m", meters, sigma));
                if (attempt == this) sink.sample(FusionEngine.Source.RTT, stamp * 1_000_000L, meters, sigma);
                return;
            }
            if (++failures >= 4) { retry("无有效测距"); return; }
            timers.postDelayed(this::request, 1800);
            sink.status("RTT · 等待有效测距");
        }
    }
}
