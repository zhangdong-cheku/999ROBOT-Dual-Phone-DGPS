package com.robot999.dgps;

import android.Manifest;
import android.annotation.SuppressLint;
import android.content.Context;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.hardware.camera2.*;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Size;
import android.util.SizeF;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Locale;

/** Optional Camera2 range sensor. Call start/stop/calibrate from the UI thread. */
public final class BeaconCamera {
    public interface Listener {
        /** Local elapsed realtime. NaN distance and sigma are diagnostic events only. */
        void onBeacon(long ns, double rangeM, double sigmaM, String status);
    }

    private final Context context;
    private final Listener listener;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final SharedPreferences settings;
    private volatile Session active;
    private double[] ray;

    public BeaconCamera(Context context, Listener listener) {
        this.context = context.getApplicationContext();
        this.listener = listener;
        settings = this.context.getSharedPreferences("beacon", Context.MODE_PRIVATE);
    }

    /** Zero loads a known-distance calibration. Otherwise specify the measured diameter in metres. */
    public void start(double targetWidthM) {
        stop();
        if (context.checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            status("未授权相机，视觉已停用");
            return;
        }
        if (targetWidthM != 0 && !(targetWidthM >= .005 && targetWidthM <= .50)) {
            status("黑圈直径请用米，填 0 启用距离标定");
            return;
        }
        Session session = new Session(targetWidthM);
        active = session;
        session.worker.post(session::open);
    }

    public void stop() {
        Session old = active;
        active = null;
        ray = null;
        if (old != null) old.worker.post(old::close);
    }

    public boolean calibrate(double knownDistanceM) {
        Session s = active;
        if (s == null || s.key == null) return false;
        double value = s.track.calibratedScale(knownDistanceM, SystemClock.elapsedRealtimeNanos());
        if (!Double.isFinite(value)) return false;
        settings.edit().putFloat(s.key, (float) value).apply();
        s.scale = value;
        s.widthM = 0;
        return true;
    }

    /** Valid in the positive-range callback only. Direction from lens to beacon in Android device axes. */
    public double[] deviceRay() { return ray == null ? null : ray.clone(); }

    private void status(String text) {
        ray = null;
        listener.onBeacon(SystemClock.elapsedRealtimeNanos(), Double.NaN, Double.NaN, text);
    }

    private final class Session extends CameraDevice.StateCallback {
        private final HandlerThread thread = new HandlerThread("dgps-beacon");
        private final Handler worker;
        private CameraCharacteristics chars;
        private Size size;
        private CameraDevice device;
        private CameraCaptureSession capture;
        private ImageReader reader;
        private String id;
        private boolean opening, front, realtime;
        private long lastReadNs;
        private final LinkedHashMap<Long, TotalCaptureResult> results = new LinkedHashMap<>();
        private VisualBeacon.Hit pending;
        private long pendingStamp, pendingReceipt;

        // These fields belong to the UI thread.
        private String key;
        private double widthM, scale;
        private VisualBeacon.Track track = new VisualBeacon.Track();

        Session(double widthM) {
            this.widthM = widthM;
            thread.start();
            worker = new Handler(thread.getLooper());
        }

        private void fail(String message) {
            close();
            ui.post(() -> {
                if (active == this) {
                    active = null;
                    status(message);
                }
            });
        }

        private void close() {
            // Camera2 still owes us onOpened/onError when stop races with openCamera.
            if (opening) return;
            if (capture != null) { capture.close(); capture = null; }
            if (device != null) { device.close(); device = null; }
            if (reader != null) { reader.close(); reader = null; }
            thread.quitSafely();
        }

        @SuppressLint("MissingPermission")
        private void open() {
            if (active != this) { close(); return; }
            CameraManager cm = context.getSystemService(CameraManager.class);
            try {
                for (String candidate : cm.getCameraIdList()) {
                    CameraCharacteristics c = cm.getCameraCharacteristics(candidate);
                    Integer facing = c.get(CameraCharacteristics.LENS_FACING);
                    if (facing == null || facing == CameraMetadata.LENS_FACING_EXTERNAL) continue;
                    StreamConfigurationMap map = c.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
                    Size[] sizes = map == null ? null : map.getOutputSizes(ImageFormat.YUV_420_888);
                    if (sizes == null) continue;
                    Size best = null;
                    for (Size s : sizes) {
                        int area = s.getWidth() * s.getHeight();
                        if (area < 320 * 240 || area > 1280 * 1024) continue;
                        if (best == null || area > best.getWidth() * best.getHeight()) best = s;
                    }
                    if (best == null) continue;
                    chars = c;
                    id = candidate;
                    size = best;
                    front = facing == CameraMetadata.LENS_FACING_FRONT;
                    if (!front) break;
                }
                if (id == null) { fail("无可用的前后摄 YUV 数据流"); return; }
                realtime = Integer.valueOf(CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME)
                        .equals(chars.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE));
                reader = ImageReader.newInstance(size.getWidth(), size.getHeight(), ImageFormat.YUV_420_888, 3);
                reader.setOnImageAvailableListener(this::read, worker);
                cm.openCamera(id, this, worker);
                opening = true;
                ui.post(() -> { if (active == this) status(front ? "前摄 · 请对准基站圆靶" : "后摄 · 请对准基站圆靶"); });
            } catch (CameraAccessException | RuntimeException e) {
                fail("相机不可用，请检查权限或相机占用");
            }
        }

        @SuppressWarnings("deprecation")
        @Override public void onOpened(CameraDevice camera) {
            opening = false;
            device = camera;
            if (active != this) { close(); return; }
            try {
                camera.createCaptureSession(Collections.singletonList(reader.getSurface()),
                        new CameraCaptureSession.StateCallback() {
                    @Override public void onConfigured(CameraCaptureSession session) {
                        if (active != Session.this || device == null) { session.close(); return; }
                        capture = session;
                        try {
                            CaptureRequest.Builder b = device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                            b.addTarget(reader.getSurface());
                            if (Build.VERSION.SDK_INT >= 31 && chars.getAvailableCaptureRequestKeys()
                                    .contains(CaptureRequest.SCALER_ROTATE_AND_CROP)) {
                                b.set(CaptureRequest.SCALER_ROTATE_AND_CROP, CameraMetadata.SCALER_ROTATE_AND_CROP_NONE);
                            }
                            capture.setRepeatingRequest(b.build(), metadata, worker);
                        } catch (CameraAccessException | RuntimeException e) { fail("相机采集启动失败"); }
                    }
                    @Override public void onConfigureFailed(CameraCaptureSession session) {
                        session.close();
                        fail("相机不支持当前图像流");
                    }
                }, worker);
            } catch (CameraAccessException | RuntimeException e) { fail("相机会话无法启动"); }
        }

        @Override public void onDisconnected(CameraDevice camera) {
            opening = false;
            device = camera;
            fail("相机已断开");
        }

        @Override public void onError(CameraDevice camera, int code) {
            opening = false;
            device = camera;
            fail("相机错误 " + code);
        }

        private final CameraCaptureSession.CaptureCallback metadata = new CameraCaptureSession.CaptureCallback() {
            @Override public void onCaptureCompleted(CameraCaptureSession session, CaptureRequest request, TotalCaptureResult result) {
                if (active != Session.this) return;
                Long stamp = result.get(CaptureResult.SENSOR_TIMESTAMP);
                if (stamp == null) return;
                results.put(stamp, result);
                if (results.size() > 8) results.remove(results.keySet().iterator().next());
                if (pending != null && stamp == pendingStamp) pair();
            }
        };

        private void read(ImageReader source) {
            if (active != this || reader != source) return;
            try (Image image = source.acquireLatestImage()) {
                long now = SystemClock.elapsedRealtimeNanos();
                if (image == null || now - lastReadNs < 100_000_000L) return;
                lastReadNs = now;
                Image.Plane y = image.getPlanes()[0];
                pending = VisualBeacon.detect(y.getBuffer(), image.getWidth(), image.getHeight(),
                        y.getRowStride(), y.getPixelStride());
                if (pending == null) {
                    lost((front ? "前摄" : "后摄") + " · 圆靶靠近、正对并居中");
                    return;
                }
                long stamp = image.getTimestamp();
                pendingStamp = stamp;
                pendingReceipt = now;
                if (results.containsKey(stamp)) pair();
                else worker.postDelayed(() -> {
                    if (pending != null && pendingStamp == stamp) {
                        pending = null;
                        lost("视觉帧与相机参数未同步");
                    }
                }, 95);
            } catch (RuntimeException e) { fail("相机图像读取失败"); }
        }

        private void lost(String message) {
            ui.post(() -> {
                if (active != this) return;
                track.accept(null, 0);
                status(message);
            });
        }

        private void pair() {
            VisualBeacon.Hit hit = pending;
            pending = null;
            TotalCaptureResult meta = results.remove(pendingStamp);
            if (meta == null || active != this) return;
            long ns = pendingReceipt;
            if (realtime) {
                Long exposure = meta.get(CaptureResult.SENSOR_EXPOSURE_TIME);
                Long skew = meta.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW);
                ns = pendingStamp + (exposure == null ? 0 : exposure / 2)
                        + (skew == null ? 0 : (long) (skew * hit.y / size.getHeight()));
            }
            if (Build.VERSION.SDK_INT >= 31) {
                Integer rotation = meta.get(CaptureResult.SCALER_ROTATE_AND_CROP);
                if (rotation != null && rotation != CameraMetadata.SCALER_ROTATE_AND_CROP_NONE) {
                    lost("相机自动裁切旋转，暂不测距");
                    return;
                }
            }
            Rect crop = meta.get(CaptureResult.SCALER_CROP_REGION);
            if (crop == null) crop = chars.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
            Float focal = meta.get(CaptureResult.LENS_FOCAL_LENGTH);
            float[] available = chars.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
            if (focal == null && available != null && available.length == 1) focal = available[0];
            String physical = meta.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID);
            // Do not reuse a calibration if output size, lens, or digital crop changed.
            String profile = "rings1/" + id + "/" + physical + "/" + size + "/" + crop + "/" + focal;
            double f = focalPixels(crop, focal);
            double dx = hit.x - (size.getWidth() - 1) * .5;
            double dy = hit.y - (size.getHeight() - 1) * .5;
            double offAxis = Math.hypot(dx, dy);
            if (offAxis > (Double.isFinite(f) ? .18 * f : .08 * Math.min(size.getWidth(), size.getHeight()))) {
                lost("已见圆靶，请移至画面中心");
                return;
            }
            double correction = Double.isFinite(f) ? Math.hypot(1, offAxis / f) : 1;
            VisualBeacon.Hit corrected = new VisualBeacon.Hit(hit.x, hit.y, hit.diameter / correction, hit.axisRatio,
                    hit.fitErrorPx,hit.seedX,hit.seedY);
            Integer orient = chars.get(CameraCharacteristics.SENSOR_ORIENTATION);
            boolean synced = realtime && orient != null && meta.get(CaptureResult.SCALER_CROP_REGION) != null;
            double[] direction = synced ? VisualBeacon.deviceRay(dx / f, dy / f, orient, front) : null;
            long timestamp = ns;
            ui.post(() -> report(timestamp, corrected, profile, f, direction));
        }

        // Project the active crop onto the output stream, accounting for aspect-ratio cropping.
        private double focalPixels(Rect crop, Float lens) {
            Size pixels = chars.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
            SizeF mm = chars.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
            Rect activeArray = chars.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
            if (crop == null || lens == null || pixels == null || mm == null || activeArray == null ||
                    crop.isEmpty() || !activeArray.contains(crop) ||
                    Math.abs(activeArray.exactCenterX() - crop.exactCenterX()) > 2 ||
                    Math.abs(activeArray.exactCenterY() - crop.exactCenterY()) > 2) return Double.NaN;
            double fx = lens * pixels.getWidth() / mm.getWidth();
            double fy = lens * pixels.getHeight() / mm.getHeight();
            if (Math.abs(fx - fy) > .03 * fx) return Double.NaN;
            float[] intrinsics = chars.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION);
            if (intrinsics != null && intrinsics.length >= 4 && intrinsics[0] > 0) {
                if (Math.abs(intrinsics[0] - fx) > .08 * fx || Math.abs(intrinsics[1] - fy) > .08 * fy ||
                        Math.abs(intrinsics[2] - activeArray.width() * .5) > .05 * fx ||
                        Math.abs(intrinsics[3] - activeArray.height() * .5) > .05 * fy) return Double.NaN;
            }
            double f = fx * Math.max((double) size.getWidth() / crop.width(), (double) size.getHeight() / crop.height());
            int longSide = Math.max(size.getWidth(), size.getHeight());
            return f >= .4 * longSide && f <= 3 * longSide ? f : Double.NaN;
        }

        private void report(long ns, VisualBeacon.Hit hit, String profile, double f, double[] direction) {
            if (active != this) return;
            if (!profile.equals(key)) {
                key = profile;
                track = new VisualBeacon.Track();
                scale = widthM == 0 ? settings.getFloat(key, Float.NaN) : Double.NaN;
            }
            long age = SystemClock.elapsedRealtimeNanos() - ns;
            if (age < 0 || age > 300_000_000L) {
                track.accept(null, 0);
                status("视觉帧延迟过大");
                return;
            }
            if (!track.accept(hit, ns)) { status("圆靶已识别，等待连续帧"); return; }
            boolean calibrated = Double.isFinite(scale);
            double range = hit.range(scale, f, widthM);
            if (!Double.isFinite(range)) { status("圆靶已识别，请按已知距离定标"); return; }
            // Includes scale, residual foreshortening, pixel quantization and mounting offset.
            double fractional = (calibrated ? .035 : .095) + (1 - hit.axisRatio) + (1+hit.fitErrorPx) / hit.diameter;
            double sigma = Math.hypot(.055, range * fractional);
            if (!realtime) sigma = Math.hypot(.20, sigma);
            ray = direction;
            listener.onBeacon(ns, range, sigma, String.format(Locale.US, "%s · %.3f m ±%.2f m%s",
                    calibrated ? "视觉定标" : "靶径估距", range, sigma, realtime ? "" : " · 收帧时刻"));
        }
    }
}
