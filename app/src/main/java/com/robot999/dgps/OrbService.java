package com.robot999.dgps;

import android.app.Application;
import android.app.Service;
import android.content.Intent;
import android.os.*;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.*;

/** Owns Camera2, the IMU and one native System. Only small pose messages cross Binder. */
public final class OrbService extends Service implements OrbCamera.Listener {
    static final int START=1, STATUS=2, POSE=3, FAILED=4;
    private static final String VOC_SHA="f8dd027f7a6cb88129821341194d7f2c75b77b3394257ddd0d2229863d1a3570";
    private final HandlerThread tracker=new HandlerThread("999-orb-track");
    private final Properties calibration=new Properties();
    private Handler work;
    private Messenger client;
    private OrbCamera camera;
    private File vocabulary;
    private boolean inertial,initialized,first=true;
    private volatile boolean closed,busy;
    private double initialFx,initialFy;
    private long lastStamp;

    @Override public IBinder onBind(Intent intent) {
        if(!Application.getProcessName().equals(getPackageName()+":orb3")) return null;
        tracker.start();
        work=new Handler(tracker.getLooper());
        return new Messenger(new Handler(getMainLooper(),msg->{
            if(msg.what!=START || msg.replyTo==null || closed) return false;
            if(client!=null) {
                send(msg.replyTo,FAILED,"上一会话正在退出，请稍后重试",null);
                return true;
            }
            client=msg.replyTo;
            inertial=msg.arg1!=0;
            camera=new OrbCamera(this,this);
            work.post(this::prepare);
            return true;
        })).getBinder();
    }

    private void send(Messenger target,int what,String message,Bundle values) {
        if(closed) return;
        Message m=Message.obtain(null,what);
        if(values==null) values=new Bundle();
        if(message!=null) values.putString("status",message);
        m.setData(values);
        try { target.send(m); }
        catch(RemoteException dead) { if(target==client) closed=true; }
    }
    @Override public void onError(String message) {
        send(client,FAILED,message,null);
        closed=true;
    }

    private String digest(InputStream in,OutputStream out) throws IOException {
        MessageDigest d;
        try { d=MessageDigest.getInstance("SHA-256"); }
        catch(NoSuchAlgorithmException ex) { throw new IOException(ex); }
        byte[] block=new byte[131072];
        int n;
        while((n=in.read(block))!=-1) {
            if(closed) throw new InterruptedIOException();
            d.update(block,0,n);
            if(out!=null) out.write(block,0,n);
        }
        StringBuilder hex=new StringBuilder();
        for(byte b:d.digest()) hex.append(String.format(Locale.US,"%02x",b&255));
        return hex.toString();
    }
    private File vocabulary() throws IOException {
        File dst=new File(getNoBackupFilesDir(),"ORBvoc.txt");
        if(dst.isFile()) {
            try(InputStream in=new FileInputStream(dst)) {
                if(VOC_SHA.equals(digest(in,null))) return dst;
            }
        }
        File tmp=new File(getNoBackupFilesDir(),"ORBvoc.part");
        try(InputStream in=getAssets().open("orb/ORBvoc.txt"); OutputStream out=new FileOutputStream(tmp)) {
            if(!VOC_SHA.equals(digest(in,out))) throw new IOException("词典校验失败");
        }
        Files.move(tmp.toPath(),dst.toPath(),StandardCopyOption.ATOMIC_MOVE,StandardCopyOption.REPLACE_EXISTING);
        return dst;
    }
    private void prepare() {
        try {
            send(client,STATUS,"校验离线词典，首次展开约 145 MB",null);
            vocabulary=vocabulary();
            File dir=getExternalFilesDir(null);
            if(dir==null) throw new IOException("无法访问标定目录");
            File file=new File(dir,"orb-camera.properties");
            if(file.exists()) {
                if(!file.isFile() || file.length()>16384) throw new IOException("标定文件格式或大小无效");
                try(InputStream in=new FileInputStream(file)) { calibration.load(in); }
                if(calibration.isEmpty()) throw new IOException("标定文件为空");
            }
            send(client,STATUS,"启动后摄"+(inertial?"与 IMU":"")+" · 等待采集参数",null);
            new Handler(getMainLooper()).post(()->{
                if(!closed) camera.start(inertial,!calibration.isEmpty());
            });
        } catch(IOException | RuntimeException ex) {
            onError("无法准备 ORB-SLAM3，请检查空间和标定文件 · "+ex.getMessage());
        }
    }

    // The camera worker is the sole producer. Drop images during native work, but keep
    // IMU samples until the next accepted exposure. Never queue stale images.
    @Override public boolean onFrame(long ns,int w,int h,byte[] gray,double fx,double fy,double cx,double cy,
                                     int orientation,double[] imu) {
        if(closed || busy) return false;
        long received=SystemClock.elapsedRealtimeNanos();
        busy=true;
        if(!initialized) {
            work.post(()->{
                try {
                    if(closed) return;
                    String yaml=OrbSettings.yaml(w,h,fx,fy,cx,cy,orientation,inertial,calibration);
                    File settings=new File(getCacheDir(),"orb-session.yaml");
                    Files.write(settings.toPath(),yaml.getBytes(StandardCharsets.UTF_8));
                    send(client,STATUS,"载入 ORB-SLAM3 · "+w+"×"+h+" · "+orientation+"° · "
                            +(calibration.isEmpty()?"估算参数":"已读机型标定"),null);
                    OrbNative.start(vocabulary.getAbsolutePath(),settings.getAbsolutePath(),inertial);
                    initialized=true;
                    initialFx=fx; initialFy=fy;
                    send(client,STATUS,"对准有层次的静态纹理，缓慢横移并转动",null);
                } catch(IOException | RuntimeException | LinkageError ex) {
                    onError("ORB-SLAM3 初始化失败 · "+ex.getMessage());
                } finally { busy=false; }
            });
            return false;
        }
        if(Math.abs(fx/initialFx-1)>.04 || Math.abs(fy/initialFy-1)>.04) {
            onError("后摄焦距变化超过 4%，请重新启动跟踪");
            return false;
        }
        if(inertial && lastStamp!=0 && ns-lastStamp>750_000_000L) {
            onError("跟踪间隔过长，已中止惯性积分，请重启或使用纯视觉");
            return false;
        }
        lastStamp=ns;
        return work.post(()->{
            try {
                if(closed) return;
                // No frame predates the first sample. Do not replay the vocabulary load delay.
                double[] rows=first && inertial?Arrays.copyOfRange(imu,imu.length-7,imu.length):imu;
                first=false;
                double[] pose=OrbNative.track(gray,w,h,ns,rows);
                Bundle b=new Bundle();
                b.putDoubleArray("pose",pose);
                b.putBoolean("calibrated",!calibration.isEmpty());
                b.putLong("cameraNs",ns);
                // A mono-only camera may report UNKNOWN timebase. It cannot feed ENU.
                b.putLong("elapsedNs",inertial?ns:received);
                send(client,POSE,null,b);
            } catch(RuntimeException | LinkageError ex) {
                onError("ORB-SLAM3 跟踪失败 · "+ex.getMessage());
            } finally { busy=false; }
        });
    }

    private static void exitSession() {
        // System::Shutdown requests termination but does not join every native thread.
        // This service has no persisted maps or shared state and is the sole owner of :orb3.
        android.os.Process.killProcess(android.os.Process.myPid());
    }
    @Override public void onDestroy() {
        closed=true;
        if(camera!=null) camera.release();
        if(work!=null && Application.getProcessName().equals(getPackageName()+":orb3")) {
            new Handler(getMainLooper()).postDelayed(OrbService::exitSession,1500);
            work.post(()->{
                try { if(initialized) OrbNative.stop(); }
                finally { exitSession(); }
            });
        }
        super.onDestroy();
    }
}
