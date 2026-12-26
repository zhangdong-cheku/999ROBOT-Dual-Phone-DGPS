package com.robot999.dgps;

import android.content.*;
import android.os.*;

/** Main thread. One reply binder per run so old frames never cross a stop/start boundary. */
final class OrbClient implements ServiceConnection {
    interface Listener {
        void orbStatus(String text,boolean failed);
        void orbFrame(long ns,long cameraNs,double[] raw,boolean calibrated);
    }
    private final Context context;
    private final Listener listener;
    private final boolean inertial;
    private final Handler handler=new Handler(Looper.getMainLooper(),this::reply);
    private final Runnable timeout=()->fail("ORB-SLAM3 超时，已结束本次跟踪");
    private boolean bound;

    OrbClient(Context context,Listener listener,boolean inertial) {
        this.context=context; this.listener=listener; this.inertial=inertial;
    }
    static boolean installed(Context context) {
        try {
            for(String name:context.getAssets().list("orb")) if("ORBvoc.txt".equals(name)) return true;
        } catch(java.io.IOException ignored) {}
        return false;
    }
    void start() {
        try {
            bound=context.bindService(new Intent(context,OrbService.class),this,Context.BIND_AUTO_CREATE);
            if(bound) handler.postDelayed(timeout,15000);
            else listener.orbStatus("无法启动 ORB-SLAM3 服务",true);
        } catch(RuntimeException ex) { listener.orbStatus("无法绑定 ORB-SLAM3 服务",true); }
    }
    void stop() {
        handler.removeCallbacksAndMessages(null);
        if(!bound) return;
        bound=false;
        context.unbindService(this);
    }
    private void fail(String message) {
        if(bound) listener.orbStatus(message,true);
    }
    @Override public void onServiceConnected(ComponentName name,IBinder binder) {
        if(!bound) return;
        Message m=Message.obtain(null,OrbService.START,inertial?1:0,0);
        m.replyTo=new Messenger(handler);
        try { new Messenger(binder).send(m); }
        catch(RemoteException ex) { fail("ORB-SLAM3 服务连接失败"); }
    }
    @Override public void onServiceDisconnected(ComponentName name) {
        fail("ORB-SLAM3 进程已退出 · 可重新启动或改用地面 VIO");
    }
    @Override public void onBindingDied(ComponentName name) { onServiceDisconnected(name); }
    @Override public void onNullBinding(ComponentName name) { fail("ORB-SLAM3 进程配置错误"); }
    private boolean reply(Message msg) {
        if(!bound) return true;
        handler.removeCallbacks(timeout);
        Bundle b=msg.getData();
        if(msg.what==OrbService.POSE) {
            handler.postDelayed(timeout,6000);
            listener.orbFrame(b.getLong("elapsedNs"),b.getLong("cameraNs"),
                    b.getDoubleArray("pose"),b.getBoolean("calibrated"));
        } else {
            handler.postDelayed(timeout,90000);
            listener.orbStatus(b.getString("status"),msg.what==OrbService.FAILED);
        }
        return true;
    }
}
