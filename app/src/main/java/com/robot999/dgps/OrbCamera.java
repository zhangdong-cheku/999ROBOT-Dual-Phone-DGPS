package com.robot999.dgps;

import android.annotation.SuppressLint;
import android.content.Context;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.hardware.camera2.*;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.SystemClock;
import android.util.Range;
import android.util.Size;
import android.util.SizeF;
import java.nio.ByteBuffer;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;

/** Foreground Camera2 input in native sensor orientation. No gravity or ground-plane constraint. */
final class OrbCamera {
    interface Listener {
        // Called on the camera worker. The listener can keep both arrays. False leaves IMU pending.
        boolean onFrame(long ns,int w,int h,byte[] gray,double fx,double fy,double cx,double cy,
                        int orientation,double[] imu);
        void onError(String message);
    }
    private static final double[] NO_IMU=new double[0];
    private final Context context;
    private final Listener listener;
    private final HandlerThread thread=new HandlerThread("999-orb-camera");
    private final Handler worker;
    private volatile Session active;
    private int opening;
    private boolean releasing;

    OrbCamera(Context context,Listener listener) {
        this.context=context.getApplicationContext();
        this.listener=listener;
        thread.start();
        worker=new Handler(thread.getLooper());
    }

    void start(boolean inertial,boolean calibrated) {
        stop();
        Session next=new Session(inertial,calibrated);
        active=next;
        worker.post(next::open);
    }

    void stop() {
        Session old=active;
        active=null;
        if(old!=null) worker.post(old::close);
    }

    void release() {
        stop();
        // Keep the looper alive until any in-flight openCamera callbacks can close their devices.
        worker.post(()->{ releasing=true; if(opening==0) thread.quitSafely(); });
    }

    private final class Session extends CameraDevice.StateCallback implements SensorEventListener {
        final OrbImu imu;
        final boolean calibrated;
        final LinkedHashMap<Long,TotalCaptureResult> metadata=new LinkedHashMap<>();
        SensorManager sensors;
        HandlerThread sensorThread;
        CameraCharacteristics config;
        CameraDevice camera;
        CameraCaptureSession capture;
        ImageReader reader;
        Size size;
        int orientation;
        String physicalId;
        volatile boolean closed;
        boolean awaitingOpen;
        byte[] pending;
        long stamp,receivedMs,lastFrameMs,lastExposure;

        Session(boolean inertial,boolean calibrated) {
            imu=inertial?new OrbImu():null;
            this.calibrated=calibrated;
        }
        boolean alive() { return active==this && !closed; }
        void fail(String message) {
            if(!alive()) return;
            close();
            if(active==this) listener.onError(message);
        }
        void close() {
            if(closed) return;
            closed=true;
            if(sensorThread!=null) {
                try { sensors.unregisterListener(this); }
                catch(RuntimeException ignored) { /* Sensor service disconnected. */ }
                sensorThread.quitSafely();
            }
            if(capture!=null) capture.close();
            if(camera!=null) camera.close();
            if(reader!=null) reader.close();
            pending=null;
            metadata.clear();
        }

        boolean startImu() {
            try {
                sensors=context.getSystemService(SensorManager.class);
                if(sensors==null) return false;
                Sensor a=sensors.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
                Sensor g=sensors.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
                if(a==null || g==null) return false;
                sensorThread=new HandlerThread("999-orb-imu");
                sensorThread.start();
                Handler h=new Handler(sensorThread.getLooper());
                return sensors.registerListener(this,a,5_000,0,h)
                        && sensors.registerListener(this,g,5_000,0,h);
            } catch(RuntimeException unavailable) { return false; }
        }

        @Override public void onSensorChanged(SensorEvent event) {
            if(!alive() || event.values.length<3) return;
            long ns=event.timestamp;
            long age=SystemClock.elapsedRealtimeNanos()-ns;
            if(age< -20_000_000L || age>500_000_000L) return;
            float[] v=event.values;
            if(event.sensor.getType()==Sensor.TYPE_ACCELEROMETER) imu.accel(ns,v[0],v[1],v[2]);
            else if(event.sensor.getType()==Sensor.TYPE_GYROSCOPE) imu.gyro(ns,v[0],v[1],v[2]);
        }
        @Override public void onAccuracyChanged(Sensor sensor,int accuracy) {}

        String selectCamera(CameraManager manager) throws CameraAccessException {
            for(String id:manager.getCameraIdList()) {
                CameraCharacteristics c=manager.getCameraCharacteristics(id);
                if(!Integer.valueOf(CameraMetadata.LENS_FACING_BACK)
                        .equals(c.get(CameraCharacteristics.LENS_FACING))) continue;
                if(imu!=null && !Integer.valueOf(CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME)
                        .equals(c.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE))) continue;
                StreamConfigurationMap streams=c.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
                Size[] sizes=streams==null?null:streams.getOutputSizes(ImageFormat.YUV_420_888);
                Integer rotation=c.get(CameraCharacteristics.SENSOR_ORIENTATION);
                if(sizes==null || rotation==null || rotation%90!=0) continue;
                int best=Integer.MAX_VALUE;
                for(Size s:sizes) {
                    int w=s.getWidth(),h=s.getHeight();
                    if(w<480 || h<320 || w>1440 || h>1080) continue;
                    int cost=Math.abs(w-640)+Math.abs(h-480);
                    if(cost<best) { size=s; best=cost; }
                }
                if(size==null) continue;
                config=c;
                orientation=rotation;
                return id;
            }
            return null;
        }

        @SuppressLint("MissingPermission")
        void open() {
            if(!alive()) return;
            try {
                CameraManager cm=context.getSystemService(CameraManager.class);
                String id=selectCamera(cm);
                if(id==null) {
                    fail(imu==null?"没有可用的后摄 YUV 数据流":"后摄无法与 IMU 共用实时时钟，请改用纯视觉");
                    return;
                }
                if(imu!=null && !startImu()) {
                    fail("加速度计或陀螺仪不可用，请改用纯视觉");
                    return;
                }
                reader=ImageReader.newInstance(size.getWidth(),size.getHeight(),ImageFormat.YUV_420_888,3);
                reader.setOnImageAvailableListener(this::image,worker);
                cm.openCamera(id,this,worker);
                awaitingOpen=true;
                opening++;
            } catch(CameraAccessException | RuntimeException ex) {
                fail("后摄不可用，请检查相机权限和占用");
            }
        }

        void openComplete() {
            if(!awaitingOpen) return;
            awaitingOpen=false;
            if(--opening==0 && releasing) thread.quitSafely();
        }
        @Override public void onError(CameraDevice device,int error) {
            openComplete(); device.close(); fail("后摄启动失败 · "+error);
        }
        @Override public void onDisconnected(CameraDevice device) {
            openComplete(); device.close(); fail("后摄已断开");
        }
        @SuppressWarnings("deprecation")
        @Override public void onOpened(CameraDevice device) {
            openComplete();
            if(!alive()) { device.close(); return; }
            camera=device;
            try {
                camera.createCaptureSession(Collections.singletonList(reader.getSurface()),
                        new CameraCaptureSession.StateCallback() {
                            @Override public void onConfigured(CameraCaptureSession session) {
                                if(!alive()) { session.close(); return; }
                                capture=session;
                                preview();
                            }
                            @Override public void onConfigureFailed(CameraCaptureSession session) {
                                session.close(); fail("后摄配置失败");
                            }
                        },worker);
            } catch(CameraAccessException | RuntimeException e) { fail("后摄会话建立失败"); }
        }

        void preview() {
            try {
                CaptureRequest.Builder b=camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                b.addTarget(reader.getSurface());
                List<CaptureRequest.Key<?>> keys=config.getAvailableCaptureRequestKeys();
                if(keys.contains(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE))
                    b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
                if(keys.contains(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE))
                    b.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF);
                // A corrected preview is preferable for the pinhole model when the HAL supports it.
                int[] corrections=config.get(CameraCharacteristics.DISTORTION_CORRECTION_AVAILABLE_MODES);
                if(corrections!=null && keys.contains(CaptureRequest.DISTORTION_CORRECTION_MODE))
                    for(int mode:corrections) if(mode==CameraMetadata.DISTORTION_CORRECTION_MODE_FAST)
                        b.set(CaptureRequest.DISTORTION_CORRECTION_MODE,mode);
                if(Build.VERSION.SDK_INT>=31 && keys.contains(CaptureRequest.SCALER_ROTATE_AND_CROP))
                    b.set(CaptureRequest.SCALER_ROTATE_AND_CROP,CameraMetadata.SCALER_ROTATE_AND_CROP_NONE);
                Range<Integer>[] rates=config.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES);
                Range<Integer> target=null;
                if(rates!=null && keys.contains(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE)) {
                    for(Range<Integer> rate:rates)
                        if(rate.getUpper()==30 && (target==null || rate.getLower()>target.getLower())) target=rate;
                    if(target!=null) b.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE,target);
                }
                capture.setRepeatingRequest(b.build(),callback,worker);
                lastFrameMs=SystemClock.elapsedRealtime();
                worker.postDelayed(this::checkFrames,3000);
            } catch(CameraAccessException | RuntimeException e) { fail("后摄参数不兼容"); }
        }

        void checkFrames() {
            if(!alive()) return;
            if(SystemClock.elapsedRealtime()-lastFrameMs>=3000)
                fail(imu==null?"后摄图像与采集参数未同步":"后摄与 IMU 数据无法同步，请改用纯视觉");
            else worker.postDelayed(this::checkFrames,1000);
        }

        private final CameraCaptureSession.CaptureCallback callback=new CameraCaptureSession.CaptureCallback() {
            @Override public void onCaptureCompleted(CameraCaptureSession s,CaptureRequest req,TotalCaptureResult meta) {
                if(!alive()) return;
                Long t=meta.get(CaptureResult.SENSOR_TIMESTAMP);
                if(t==null) return;
                metadata.put(t,meta);
                if(metadata.size()>10) metadata.remove(metadata.keySet().iterator().next());
                if(pending!=null && stamp==t) pair();
            }
        };

        void image(ImageReader source) {
            if(!alive()) return;
            try(Image frame=source.acquireLatestImage()) {
                if(frame==null) return;
                long now=SystemClock.elapsedRealtime();
                if(pending!=null && now-receivedMs<120) return;
                long t=frame.getTimestamp();
                if(t<=stamp) return;
                if(imu!=null) {
                    long age=SystemClock.elapsedRealtimeNanos()-t;
                    if(age<0 || age>500_000_000L) return;
                }
                if(frame.getWidth()!=size.getWidth() || frame.getHeight()!=size.getHeight()) {
                    fail("实际后摄分辨率与标定不符"); return;
                }
                Image.Plane y=frame.getPlanes()[0];
                pending=luma(y.getBuffer(),frame.getWidth(),frame.getHeight(),y.getRowStride(),y.getPixelStride());
                stamp=t;
                receivedMs=now;
            } catch(RuntimeException e) { fail("后摄灰度图读取失败"); return; }
            pair();
        }

        void pair() {
            if(!alive() || pending==null) return;
            TotalCaptureResult meta=metadata.get(stamp);
            if(meta==null) return;
            try {
                if(Build.VERSION.SDK_INT>=31) {
                    Integer r=meta.get(CaptureResult.SCALER_ROTATE_AND_CROP);
                    if(r!=null && r!=CameraMetadata.SCALER_ROTATE_AND_CROP_NONE) {
                        fail("后摄图像发生旋转，无法使用原始标定"); return;
                    }
                }
                String id=meta.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID);
                if(physicalId!=null && id!=null && !physicalId.equals(id)) {
                    fail("后摄切换了物理镜头，请重新启动跟踪"); return;
                }
                if(id!=null) physicalId=id;
                Rect ref=config.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
                Rect pre=config.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE);
                if(ref==null) { fail("缺少后摄有效阵列参数"); return; }
                if(pre==null) pre=ref;
                if(Integer.valueOf(CameraMetadata.DISTORTION_CORRECTION_MODE_OFF)
                        .equals(meta.get(CaptureResult.DISTORTION_CORRECTION_MODE))) ref=pre;
                Rect activeRect=new Rect(0,0,ref.width(),ref.height());
                Rect crop=meta.get(CaptureResult.SCALER_CROP_REGION);
                if(crop==null) crop=activeRect;
                if(crop.isEmpty() || !activeRect.contains(crop)) { fail("后摄裁切区域无效"); return; }
                // Camera2 stamps the first row's exposure start. Align to the middle of the visible rows.
                Long exposure=meta.get(CaptureResult.SENSOR_EXPOSURE_TIME);
                Long skew=meta.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW);
                long ns=stamp+(exposure==null?0:exposure/2)+(skew==null?0:Math.round((double)skew*crop.exactCenterY()/ref.height()));
                if(ns<=lastExposure) { pending=null; return; }
                double[] samples=NO_IMU;
                if(imu!=null) {
                    try { samples=imu.through(ns); }
                    catch(IllegalStateException gap) { fail(gap.getMessage()); return; }
                    if(samples==null) {
                        if(SystemClock.elapsedRealtime()-receivedMs<100) {
                            long expected=stamp;
                            worker.postDelayed(()->{ if(stamp==expected) pair(); },5);
                        } else pending=null;
                        return;
                    }
                }
                int w=size.getWidth(),h=size.getHeight();
                double[] k=intrinsics(meta,ref,pre,crop,w,h);
                if(k==null && calibrated)
                    k=new double[]{Double.NaN,Double.NaN,Double.NaN,Double.NaN};
                if(k==null) { fail("后摄缺少有效标定或焦距参数"); return; }
                byte[] gray=pending;
                pending=null;
                lastExposure=ns;
                lastFrameMs=SystemClock.elapsedRealtime();
                if(alive() && listener.onFrame(ns,w,h,gray,k[0],k[1],k[2],k[3],orientation,samples) && imu!=null)
                    imu.consumed(ns);
            } catch(RuntimeException ex) { fail("ORB-SLAM3 后摄帧处理失败"); }
        }

        // Intrinsics in output pixels after Camera2's crop and aspect-ratio center crop.
        double[] intrinsics(TotalCaptureResult meta,Rect ref,Rect pre,Rect crop,int w,int h) {
            float[] k=meta.get(CaptureResult.LENS_INTRINSIC_CALIBRATION);
            if(k==null) k=config.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION);
            double fx,fy,cx=ref.width()*.5,cy=ref.height()*.5;
            if(k!=null && k.length>=4 && k[0]>0 && k[1]>0) {
                fx=k[0]; fy=k[1]; cx=k[2]+pre.left-ref.left; cy=k[3]+pre.top-ref.top;
            } else {
                Float focal=meta.get(CaptureResult.LENS_FOCAL_LENGTH);
                float[] lenses=config.get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
                if(focal==null && lenses!=null && lenses.length==1) focal=lenses[0];
                Size px=config.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
                SizeF mm=config.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
                if(focal==null || px==null || mm==null) return null;
                fx=focal*px.getWidth()/mm.getWidth();
                fy=focal*px.getHeight()/mm.getHeight();
            }
            double scale=Math.max((double)w/crop.width(),(double)h/crop.height());
            fx*=scale; fy*=scale;
            cx=(w-1)*.5+(cx-crop.exactCenterX())*scale;
            cy=(h-1)*.5+(cy-crop.exactCenterY())*scale;
            if(!(fx>.25*w && fx<5*w && Math.abs(fx-fy)<.1*fx && cx>0 && cx<w && cy>0 && cy<h))
                return null;
            return new double[]{fx,fy,cx,cy};
        }
    }

    private static byte[] luma(ByteBuffer src,int width,int height,int stride,int step) {
        int offset=src.position();
        byte[] out=new byte[width*height];
        for(int row=0;row<height;row++) {
            int base=offset+row*stride;
            if(step==1) {
                src.position(base);
                src.get(out,row*width,width);
            } else {
                for(int col=0;col<width;col++) out[row*width+col]=src.get(base+col*step);
            }
        }
        return out;
    }
}
