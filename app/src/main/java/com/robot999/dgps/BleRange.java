package com.robot999.dgps;

import android.annotation.SuppressLint;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothManager;
import android.bluetooth.le.*;
import android.content.Context;
import android.os.Handler;
import android.os.Looper;
import android.os.ParcelUuid;
import android.os.SystemClock;
import java.nio.ByteBuffer;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Optional 1-D proximity aid. The Base sends just the current UDP session ID in
 * a 128-bit service-data field (26 bytes plus flags). It does not advertise the
 * phone name or coordinates. A matching session selects a peer, not an identity.
 */
@SuppressLint("MissingPermission")
final class BleRange {
    private static final ParcelUuid SERVICE = ParcelUuid.fromString("95f189ea-dfe0-4270-b0b4-d8ab8a9c2f60");
    private final Context context;
    private final boolean base;
    private final long session;
    private final byte[] token;
    private final RadioSink sink;
    private final Handler main = new Handler(Looper.getMainLooper());
    private final SignalWindow signal = new SignalWindow();
    private BluetoothAdapter radio;
    private BluetoothLeAdvertiser advertiser;
    private BluetoothLeScanner scanner;
    private AdvertiseCallback advertising;
    private ScanCallback scanning;
    private long started;
    private String lastStatus;

    BleRange(Context context, boolean base, long baseSession, RadioSink sink) {
        this.context = context.getApplicationContext();
        this.base = base;
        this.session = baseSession;
        this.token = ByteBuffer.allocate(8).putLong(baseSession).array();
        this.sink = sink;
    }

    void start() {
        if (Looper.myLooper() != Looper.getMainLooper()) { main.post(this::start); return; }
        if (radio != null) return;
        lastStatus = null;
        if (session == 0) { status("等待基站会话"); return; }
        started = SystemClock.elapsedRealtimeNanos();
        signal.clear();
        try {
            BluetoothManager manager = context.getSystemService(BluetoothManager.class);
            radio = manager != null ? manager.getAdapter() : null;
            if (radio == null) { status("无蓝牙适配器"); return; }
            checkPower.run();
        } catch (SecurityException e) {
            stop();
            status("需附近设备和定位权限");
        } catch (RuntimeException e) {
            stop();
            status("当前设备无法启动");
        }
    }

    // Peer capability flags can remain unchanged while the local radio is off.
    // Recover on the next power-on without repeatedly restarting an active scan.
    private final Runnable checkPower = new Runnable() {
        @Override public void run() {
            if (radio == null) return;
            try {
                if (!radio.isEnabled()) {
                    releaseRadio();
                    status("蓝牙未开启");
                } else if (advertising == null && scanning == null) {
                    started = SystemClock.elapsedRealtimeNanos();
                    if (base) advertise(radio);
                    else listen(radio);
                    if (advertising == null && scanning == null) return;
                }
                if (radio != null) main.postDelayed(this, 3000);
            } catch (SecurityException e) {
                stop();
                status("需附近设备和定位权限");
            } catch (RuntimeException e) {
                stop();
                status("当前设备无法启动");
            }
        }
    };

    private void status(String message) {
        if (!message.equals(lastStatus)) {
            lastStatus = message;
            sink.status("BLE " + message);
        }
    }

    private void advertise(BluetoothAdapter adapter) {
        advertiser = adapter.getBluetoothLeAdvertiser();
        if (advertiser == null) { status("不支持广播"); return; }
        AdvertiseData data = new AdvertiseData.Builder().addServiceData(SERVICE, token).build();
        AdvertiseSettings settings = new AdvertiseSettings.Builder()
                .setAdvertiseMode(AdvertiseSettings.ADVERTISE_MODE_LOW_LATENCY)
                .setTxPowerLevel(AdvertiseSettings.ADVERTISE_TX_POWER_MEDIUM)
                .setConnectable(false).build();
        advertising = new AdvertiseCallback() {
            @Override public void onStartSuccess(AdvertiseSettings settingsInEffect) {
                main.post(() -> { if (advertising == this) status("基站信标已广播"); });
            }
            @Override public void onStartFailure(int errorCode) {
                main.post(() -> {
                    if (advertising != this) return;
                    stop();
                    status("广播不可用 (" + errorCode + ")");
                });
            }
        };
        advertiser.startAdvertising(settings, data, advertising);
    }

    private void listen(BluetoothAdapter adapter) {
        scanner = adapter.getBluetoothLeScanner();
        if (scanner == null) { status("不支持扫描"); return; }
        ScanSettings settings = new ScanSettings.Builder()
                .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).setReportDelay(0).build();
        ScanFilter filter = new ScanFilter.Builder().setServiceData(SERVICE, token).build();
        scanning = new ScanCallback() {
            @Override public void onScanResult(int callbackType, ScanResult result) {
                main.post(() -> { if (scanning == this) receive(result); });
            }
            @Override public void onBatchScanResults(List<ScanResult> results) {
                main.post(() -> {
                    if (scanning != this || results == null) return;
                    for (ScanResult result : results) receive(result);
                });
            }
            @Override public void onScanFailed(int errorCode) {
                main.post(() -> {
                    if (scanning != this) return;
                    stop();
                    status("扫描不可用 (" + errorCode + ")");
                });
            }
        };
        scanner.startScan(Collections.singletonList(filter), settings, scanning);
        main.postDelayed(checkSignal, 3000);
        status("等待本次基站信标");
    }

    private final Runnable checkSignal = new Runnable() {
        @Override public void run() {
            if (scanning == null) return;
            long now = SystemClock.elapsedRealtimeNanos();
            if (now - signal.newest > 3000000000L) status("未收到本次基站信标");
            else if (now - signal.published > 3500000000L) status("信号不稳定，暂停粗测距");
            if (scanning != null) main.postDelayed(this, 1500);
        }
    };

    private void receive(ScanResult result) {
        if (result == null || result.getScanRecord() == null || result.getTimestampNanos() < started) return;
        if (!Arrays.equals(token, result.getScanRecord().getServiceData(SERVICE))) return;
        long now = SystemClock.elapsedRealtimeNanos();
        if (!signal.add(now, result.getTimestampNanos(), result.getRssi()) || !signal.estimate(now)) return;
        status(String.format(Locale.CHINA, "约 %.1f m · %s", signal.meters,
                signal.calibrated ? "已标定粗测" : "未标定粗测"));
        if (scanning != null) sink.sample(FusionEngine.Source.RSSI, signal.published, signal.meters, signal.sigma);
    }

    /** Use at the known-origin step after holding both antennas still for ~4 s.
     * The one-metre intercept is session-specific. No persistent device tracking. */
    boolean calibrate(double knownDistanceM) {
        if (Looper.myLooper() != Looper.getMainLooper() || scanning == null) return false;
        boolean ok = signal.calibrate(SystemClock.elapsedRealtimeNanos(), knownDistanceM);
        status(ok ? "本次距离标定成功" : "需在 0.5～3 m 处静置约 4 秒后标定");
        return ok;
    }

    void stop() {
        if (Looper.myLooper() != Looper.getMainLooper()) { main.post(this::stop); return; }
        main.removeCallbacks(checkPower);
        radio = null;
        releaseRadio();
    }

    private void releaseRadio() {
        main.removeCallbacks(checkSignal);
        try {
            if (advertising != null && advertiser != null) advertiser.stopAdvertising(advertising);
        } catch (RuntimeException ignored) {}
        try {
            if (scanning != null && scanner != null) scanner.stopScan(scanning);
        } catch (RuntimeException ignored) {}
        advertising = null;
        scanning = null;
        advertiser = null;
        scanner = null;
        signal.clear();
    }

    /** Median RSSI and median absolute deviation over non-overlapping windows.
     * RSSI depends on antenna pattern, housing and reflections. The generous
     * uncertainty is essential even after fitting the reference strength. */
    static final class SignalWindow {
        private static final double LOSS_DB_PER_DECADE = 21;
        private final long[] times = new long[64];
        private final int[] values = new int[times.length];
        private int write, size;
        private double oneMeterDbm = -59;
        private double median, mad;
        private long center, lastWindow;
        long newest, published;
        boolean calibrated;
        double meters, sigma;

        void clear() {
            size = write = 0;
            newest = published = lastWindow = 0;
            calibrated = false;
            oneMeterDbm = -59;
        }

        boolean add(long now, long ns, int dbm) {
            if (ns <= newest || ns > now || now - ns > 500000000L ||
                    dbm < -94 || dbm > -20 || (size > 0 && ns - newest < 40000000L)) return false;
            if (ns - newest > 1000000000L) size = 0;
            times[write] = newest = ns;
            values[write] = dbm;
            write = (write + 1) % times.length;
            size = Math.min(size + 1, times.length);
            return true;
        }

        private boolean stats(long maxSpan, int minCount, long minSpan) {
            int count = 0;
            long oldest = newest;
            int[] sorted = new int[size];
            for (int i = 0; i < size; i++) {
                int j = (write + times.length - 1 - i) % times.length;
                if (newest - times[j] > maxSpan) break;
                oldest = times[j];
                sorted[count++] = values[j];
            }
            if (count < minCount || newest - oldest < minSpan) return false;
            center = oldest + (newest - oldest) / 2;
            Arrays.sort(sorted, 0, count);
            median = (sorted[(count-1)/2] + sorted[count/2]) / 2.0;
            for (int i = 0; i < count; i++) sorted[i] = (int) Math.abs(2 * (sorted[i] - median));
            Arrays.sort(sorted, 0, count);
            mad = (sorted[(count-1)/2] + sorted[count/2]) / 4.0;
            return true;
        }

        boolean estimate(long now) {
            if (newest - lastWindow < 1400000000L || !stats(1100000000L, 3, 150000000L)
                    || now - center > 750000000L || mad > 4.5 || median < -90) return false;
            double range = Math.pow(10, (oneMeterDbm - median) / LOSS_DB_PER_DECADE);
            if (range < .12 || range > 25) return false;
            meters = range;
            sigma = Math.hypot(calibrated ? 3 : 5, meters * ((calibrated ? .72 : 1.1) + .1 * mad));
            published = center;
            lastWindow = newest;
            return true;
        }

        boolean calibrate(long now, double distance) {
            if (!(distance >= .5 && distance <= 3) || now - newest > 500000000L
                    || !stats(4000000000L, 8, 2000000000L) || mad > 3) return false;
            double intercept = median + LOSS_DB_PER_DECADE * Math.log10(distance);
            if (intercept < -82 || intercept > -30) return false;
            oneMeterDbm = intercept;
            calibrated = true;
            // Calibration and range updates must use disjoint signal samples.
            lastWindow = newest;
            size = 0;
            return true;
        }
    }
}
