package com.robot999.dgps;

import android.annotation.SuppressLint;
import android.content.Context;
import android.graphics.*;
import android.hardware.camera2.*;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.Image;
import android.media.ImageReader;
import android.os.*;
import android.util.Size;
import android.util.SizeF;
import java.io.*;
import java.util.*;

/** Separate, foreground-only back camera session. Never opens concurrently with the beacon reader. */
final class VioCamera {
    interface Listener {
        void frame(VioTracker.Fix fix, Cloud cloud,String save);
        void status(String text,boolean ended);
    }
    static final class Cloud {
        final float[] points,keys;
        Cloud(VioMap map) {
            int n=0;
            for(int i=0;i<map.size();i++) n+=(map.get(i).points.length+4)/5;
            points=new float[2*n]; keys=new float[2*map.size()];
            int j=0;
            for(int i=0;i<map.size();i++) {
                VioMap.Frame k=map.get(i);
                keys[2*i]=(float)k.x; keys[2*i+1]=(float)k.y;
                double c=Math.cos(k.yaw),s=Math.sin(k.yaw);
                for(int q=0;q<k.points.length;q+=5) {
                    VioMap.Feature f=k.points[q];
                    points[j++]=(float)(k.x+c*f.x-s*f.y);
                    points[j++]=(float)(k.y+s*f.x+c*f.y);
                }
            }
        }
    }
    private final Context context;
    private final Listener listener;
    private final Handler ui=new Handler(Looper.getMainLooper());
    private final HandlerThread thread=new HandlerThread("999-ground-map");
    private final Handler worker;
    private volatile Session active;
    private int opening;
    private boolean releasing;

    VioCamera(Context context,Listener listener) {
        this.context=context.getApplicationContext(); this.listener=listener;
        thread.start(); worker=new Handler(thread.getLooper());
    }
    void start(File file,boolean load,boolean extend,double height) {
        stop();
        Session s=new Session(file,load,extend,height); active=s;
        worker.post(s::open);
    }
    void stop() {
        Session old=active; active=null;
        if(old!=null) worker.post(old::close);
    }
    void release() {
        stop(); worker.post(()->{ releasing=true; if(opening==0) thread.quitSafely(); });
    }

    private final class Session extends CameraDevice.StateCallback {
        final File file;
        final boolean load,extend;
        final double height;
        final VioSensors imu=new VioSensors(context);
        CameraCharacteristics config;
        CameraDevice camera;
        CameraCaptureSession capture;
        ImageReader reader;
        String id,saveState;
        Size size;
        int orientation,revision=-1,saved;
        volatile boolean ended;
        boolean awaitingOpen;
        void openComplete() {
            if(!awaitingOpen) return;
            awaitingOpen=false;
            if(--opening==0 && releasing) thread.quitSafely();
        }
        long sampled,stamp,received,started,lastSave,lastStatus;
        final LinkedHashMap<Long,TotalCaptureResult> metadata=new LinkedHashMap<>();
        VioFeatures.Point[] pending;
        VioStore store;
        VioTracker tracker;

        Session(File file,boolean load,boolean extend,double height) {
            this.file=file; this.load=load; this.extend=extend; this.height=height;
            saveState=extend?"等待建图":"只读";
        }
        boolean alive() { return active==this && !ended; }
        void status(String text) {
            long now=SystemClock.elapsedRealtimeNanos();
            if(now-lastStatus<240_000_000L) return;
            lastStatus=now;
            ui.post(()->{ if(alive()) listener.status(text,false); });
        }
        void fail(String text) {
            close();
            ui.post(()->{ if(active==this) { active=null; listener.status(text,true); } });
        }
        void persist(boolean force) {
            if(!extend || store==null || tracker==null || tracker.revision==saved) return;
            long now=SystemClock.elapsedRealtimeNanos();
            if(!force && lastSave!=0 && now-lastSave<2_500_000_000L) return;
            lastSave=now;
            try {
                store.save(file);
                saved=tracker.revision; saveState="已存 "+store.map.size()+" 帧";
            } catch(IOException | RuntimeException e) {
                saveState="保存失败，请检查空间";
                if(force) ui.post(()->listener.status("视觉地图保存失败，已保留上次有效文件",false));
            }
        }
        void close() {
            if(ended) return;
            ended=true;
            imu.stop();
            if(capture!=null) capture.close();
            if(camera!=null) camera.close();
            if(reader!=null) reader.close();
            pending=null; metadata.clear(); persist(true);
        }
        @SuppressLint("MissingPermission")
        void open() {
            if(!alive()) return;
            try {
                if(load) {
                    store=VioStore.open(file);
                    if(Math.abs(store.height-height)>.001) { fail("安装高度已变化，请恢复建图高度或另建地图"); return; }
                    if(extend) saveState="已存 "+store.map.size()+" 帧";
                } else if(file.exists()) { fail("名称重复，请重新新建"); return; }
                if(!imu.start()) { fail("需要可用的加速度计和陀螺仪"); return; }
                CameraManager cm=context.getSystemService(CameraManager.class);
                for(String candidate:cm.getCameraIdList()) {
                    CameraCharacteristics ch=cm.getCameraCharacteristics(candidate);
                    if(!Integer.valueOf(CameraMetadata.LENS_FACING_BACK).equals(ch.get(CameraCharacteristics.LENS_FACING))
                        || !Integer.valueOf(CameraMetadata.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME)
                                .equals(ch.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE))) continue;
                    StreamConfigurationMap map=ch.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
                    Size[] sizes=map==null?null:map.getOutputSizes(ImageFormat.YUV_420_888);
                    Integer rot=ch.get(CameraCharacteristics.SENSOR_ORIENTATION);
                    if(sizes==null || rot==null) continue;
                    int cost=Integer.MAX_VALUE;
                    for(Size d:sizes) {
                        int w=d.getWidth(),h=d.getHeight();
                        if(w<480 || h<320 || w>1440 || h>1080) continue;
                        int k=Math.abs(w-640)+Math.abs(h-480);
                        if(k<cost) { size=d; cost=k; }
                    }
                    if(size==null) continue;
                    id=candidate; config=ch; orientation=rot; break;
                }
                if(id==null) { fail("缺少与 IMU 共用时钟的后摄 YUV 数据流"); return; }
                reader=ImageReader.newInstance(size.getWidth(),size.getHeight(),ImageFormat.YUV_420_888,3);
                reader.setOnImageAvailableListener(this::image,worker);
                started=SystemClock.elapsedRealtimeNanos();
                cm.openCamera(id,this,worker);
                awaitingOpen=true; opening++;
                status("后摄向下，静止约 1 秒 · "+size);
            } catch(IOException ex) { fail("地图读取失败，请选择完整的本机地图"); }
            catch(RuntimeException | CameraAccessException ex) { fail("相机或 IMU 不可用，请检查权限和占用"); }
        }
        @Override public void onError(CameraDevice device,int error) { openComplete(); device.close(); fail("相机启动失败 · "+error); }
        @Override public void onDisconnected(CameraDevice device) { openComplete(); device.close(); fail("后摄已断开"); }
        @SuppressWarnings("deprecation")
        @Override public void onOpened(CameraDevice device) {
            openComplete();
            if(!alive()) { device.close(); return; }
            camera=device;
            try {
                device.createCaptureSession(Collections.singletonList(reader.getSurface()),
                    new CameraCaptureSession.StateCallback() {
                        @Override public void onConfigured(CameraCaptureSession session) {
                            if(!alive()) { session.close(); return; }
                            capture=session;
                            try {
                                CaptureRequest.Builder b=device.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);
                                b.addTarget(reader.getSurface());
                                List<CaptureRequest.Key<?>> keys=config.getAvailableCaptureRequestKeys();
                                if(keys.contains(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE))
                                    b.set(CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE,CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF);
                                if(keys.contains(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE))
                                    b.set(CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE,CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF);
                                if(Build.VERSION.SDK_INT>=31 && keys.contains(CaptureRequest.SCALER_ROTATE_AND_CROP))
                                    b.set(CaptureRequest.SCALER_ROTATE_AND_CROP,CameraMetadata.SCALER_ROTATE_AND_CROP_NONE);
                                session.setRepeatingRequest(b.build(),callback,worker);
                            } catch(CameraAccessException | RuntimeException e) { fail("相机参数不兼容"); }
                        }
                        @Override public void onConfigureFailed(CameraCaptureSession s) { s.close(); fail("后摄配置失败"); }
                    },worker);
            } catch(RuntimeException | CameraAccessException e) { fail("无法建立后摄会话"); }
        }
        private final CameraCaptureSession.CaptureCallback callback=new CameraCaptureSession.CaptureCallback() {
            @Override public void onCaptureCompleted(CameraCaptureSession s,CaptureRequest req,TotalCaptureResult result) {
                if(!alive()) return;
                Long t=result.get(CaptureResult.SENSOR_TIMESTAMP);
                if(t==null) return;
                metadata.put(t,result);
                if(metadata.size()>10) metadata.remove(metadata.keySet().iterator().next());
                if(pending!=null && t==stamp) pair();
            }
        };
        void image(ImageReader source) {
            if(!alive()) return;
            try(Image frame=source.acquireLatestImage()) {
                if(frame==null) return;
                long now=SystemClock.elapsedRealtimeNanos(), t=frame.getTimestamp();
                if(pending!=null && now-received<140_000_000L) return;
                if(pending!=null) { pending=null; status("等待影像和 IMU 同步"); }
                if(t-sampled<62_000_000L || now-t>260_000_000L || t>now) return;
                stamp=sampled=t; received=now;
                Image.Plane y=frame.getPlanes()[0];
                pending=VioFeatures.detect(y.getBuffer(),frame.getWidth(),frame.getHeight(),
                        y.getRowStride(),y.getPixelStride());
                pair();
            } catch(RuntimeException e) { fail("后摄图像处理失败"); }
        }
        void pair() {
            if(!alive() || pending==null) return;
            TotalCaptureResult meta=metadata.get(stamp);
            if(meta==null) return;
            try {
                Rect ref=config.get(CameraCharacteristics.SENSOR_INFO_ACTIVE_ARRAY_SIZE);
                Rect pre=config.get(CameraCharacteristics.SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE);
                if(ref==null) { fail("缺少后摄有效阵列"); return; }
                if(pre==null) pre=ref;
                if(Integer.valueOf(CameraMetadata.DISTORTION_CORRECTION_MODE_OFF)
                        .equals(meta.get(CaptureResult.DISTORTION_CORRECTION_MODE))) ref=pre;
                Rect activeRect=new Rect(0,0,ref.width(),ref.height());
                Rect crop=meta.get(CaptureResult.SCALER_CROP_REGION);
                if(crop==null) crop=activeRect;
                if(crop.isEmpty() || !activeRect.contains(crop)) {
                    fail("缺少有效的图像裁切参数"); return;
                }
                Long exposure=meta.get(CaptureResult.SENSOR_EXPOSURE_TIME);
                Long skew=meta.get(CaptureResult.SENSOR_ROLLING_SHUTTER_SKEW);
                long t=stamp+(exposure==null?0:exposure/2)+(skew==null?0:(long)(skew*crop.exactCenterY()/ref.height()));
                VioImu.Pose pose=imu.pose(t);
                if(pose==null) {
                    if(SystemClock.elapsedRealtimeNanos()-received<55_000_000L) {
                        long expected=stamp;
                        worker.postDelayed(()->{ if(stamp==expected) pair(); },10);
                    } else {
                        pending=null;
                        status(SystemClock.elapsedRealtimeNanos()-started<2_000_000_000L?
                                "保持静止 · 惯性初始化":"请静止 1 秒，检查相机及 IMU 时钟");
                    }
                    return;
                }
                VioFeatures.Point[] image=pending; pending=null;
                if(Build.VERSION.SDK_INT>=31) {
                    Integer r=meta.get(CaptureResult.SCALER_ROTATE_AND_CROP);
                    if(r!=null && r!=CameraMetadata.SCALER_ROTATE_AND_CROP_NONE) {fail("相机自动旋转，无法对齐");return;}
                }
                int w=size.getWidth(),h=size.getHeight();
                double scale=Math.max((double)w/crop.width(),(double)h/crop.height());
                float[] k=meta.get(CaptureResult.LENS_INTRINSIC_CALIBRATION);
                if(k==null) k=config.get(CameraCharacteristics.LENS_INTRINSIC_CALIBRATION);
                double fx,fy,cx=activeRect.exactCenterX(),cy=activeRect.exactCenterY();
                Float f=meta.get(CaptureResult.LENS_FOCAL_LENGTH);
                Size pixels=config.get(CameraCharacteristics.SENSOR_INFO_PIXEL_ARRAY_SIZE);
                SizeF mm=config.get(CameraCharacteristics.SENSOR_INFO_PHYSICAL_SIZE);
                if(k!=null && k.length>=4 && k[0]>0 && k[1]>0) {
                    fx=k[0]; fy=k[1]; cx=k[2]+pre.left-ref.left; cy=k[3]+pre.top-ref.top;
                } else if(f!=null && pixels!=null && mm!=null) {
                    fx=f*pixels.getWidth()/mm.getWidth(); fy=f*pixels.getHeight()/mm.getHeight();
                } else { fail("缺少相机内参，不能确定米制尺度"); return; }
                fx*=scale; fy*=scale;
                cx=(w-1)*.5+(cx-crop.exactCenterX())*scale;
                cy=(h-1)*.5+(cy-crop.exactCenterY())*scale;
                if(!(fx>.35*w && fx<4*w && Math.abs(fx-fy)<.06*fx && Math.abs(cx-w*.5)<.1*w && Math.abs(cy-h*.5)<.1*h)) {
                    fail("后摄内参或裁切异常，请使用标准镜头"); return;
                }
                String profile=id+"/"+meta.get(CaptureResult.LOGICAL_MULTI_CAMERA_ACTIVE_PHYSICAL_ID)+"/"+orientation+"/"+size+"/"+crop;
                if(store==null) store=new VioStore(new VioMap(),profile,height,fx,fy);
                if(!store.compatible(profile,height,fx,fy)) { fail("镜头或焦距已改变，暂停定位以保护地图"); return; }
                if(tracker==null) tracker=new VioTracker(height,store.map,extend);
                VioMap.Feature[] points=VioTracker.project(image,pose,orientation,fx,fy,cx,cy,height);
                VioTracker.Fix fix=tracker.update(t,pose,points);
                Cloud cloud=null;
                if(revision!=tracker.revision) { cloud=new Cloud(store.map); revision=tracker.revision; }
                final Cloud snapshot=cloud;
                String msg=pose.ground(0,0,orientation,height)==null?"请将后摄朝下":saveState;
                ui.post(()->{ if(alive()) listener.frame(fix,snapshot,msg); });
                persist(false);
            } catch(RuntimeException ex) { fail("投影或地图匹配失败，已停止会话"); }
        }
    }
}
