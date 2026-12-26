package com.robot999.dgps;

import android.annotation.SuppressLint;
import android.content.Context;
import android.os.*;
import android.ranging.*;
import android.ranging.oob.*;

import java.io.*;
import java.net.*;
import java.time.Duration;
import java.util.*;
import java.util.concurrent.*;

/** API 36 only. Android negotiates the common ranging technology. The existing
 * Base heartbeat supplies the peer and session, TCP transports OOB messages.
 * This protocol is for an isolated trusted hotspot, not a public network. */
@SuppressLint({"MissingPermission","NewApi"})
final class PlatformRange implements AutoCloseable {
    private static final int PORT = 19991;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final Context context;
    private final boolean base;
    private final long sessionId;
    private final String ip;
    private final RadioSink sink;
    private volatile boolean active;
    private volatile ServerSocket server;
    private volatile Socket socket;
    private RangingSession ranging;
    private RangingManager manager;
    private String capabilities = "";
    private Transport transport;
    private final RangingManager.RangingCapabilitiesCallback listener = this::capabilities;

    PlatformRange(Context c, boolean base, long sessionId, String ip, RadioSink sink) {
        context=c; this.base=base; this.sessionId=sessionId; this.ip=ip; this.sink=sink;
    }

    void start() {
        manager=context.getSystemService(RangingManager.class);
        if (manager==null) { sink.status("系统测距服务不可用"); return; }
        active=true;
        manager.registerCapabilitiesCallback(context.getMainExecutor(),listener);
        connect();
    }
    private void capabilities(RangingCapabilities c) {
        if (!active) return;
        List<String> list=new ArrayList<>();
        for (Map.Entry<Integer,Integer> entry:c.getTechnologyAvailability().entrySet()) {
            FusionEngine.Source src=source(entry.getKey());
            if (entry.getValue()==RangingCapabilities.ENABLED && src!=null) list.add(src.text);
        }
        capabilities=list.isEmpty() ? "暂无可用无线测距" : String.join("/",list);
        sink.status(capabilities);
    }
    private static FusionEngine.Source source(int type) {
        switch (type) {
            case RangingManager.UWB: return FusionEngine.Source.UWB;
            case RangingManager.BLE_CS: return FusionEngine.Source.CS;
            case RangingManager.WIFI_NAN_RTT: return FusionEngine.Source.RTT;
            case RangingManager.BLE_RSSI: return FusionEngine.Source.RSSI;
            default: return null;
        }
    }

    private void connect() {
        if (!active) return;
        sink.status(base ? "系统测距 · 等待流动站" : "系统测距 · 连接基站");
        new Thread(() -> {
            try {
                if (base) {
                    try (ServerSocket ss=new ServerSocket()) {
                        server=ss;
                        ss.setReuseAddress(true);
                        ss.bind(new InetSocketAddress(PORT),1);
                        if (!active) return;
                        socket=ss.accept();
                    }
                } else {
                    socket=new Socket();
                    socket.connect(new InetSocketAddress(ip,PORT),2200);
                }
                Socket s=socket;
                if (!active) { s.close(); return; }
                s.setSoTimeout(3000);
                s.setTcpNoDelay(true);
                DataInputStream in=new DataInputStream(s.getInputStream());
                DataOutputStream out=new DataOutputStream(s.getOutputStream());
                if (!base) { out.writeLong(sessionId); out.flush(); }
                if (in.readLong()!=sessionId) throw new IOException();
                if (base) { out.writeLong(sessionId); out.flush(); }
                s.setSoTimeout(0);
                ui.post(() -> { if (active) open(new Transport(s,in,out)); });
            } catch (IOException | RuntimeException ex) {
                ui.post(() -> restart(null,"测距握手未成功"));
            }
        },"ranging-connect").start();
    }

    private void open(Transport link) {
        transport=link;
        try {
            DeviceHandle handle=new DeviceHandle.Builder(
                    new RangingDevice.Builder().setUuid(new UUID(999,sessionId)).build(),link).build();
            RangingConfig config;
            if (base) config=new OobResponderRangingConfig.Builder(handle).build();
            else config=new OobInitiatorRangingConfig.Builder().addDeviceHandle(handle)
                    .setFastestRangingInterval(Duration.ofMillis(100))
                    .setSlowestRangingInterval(Duration.ofSeconds(3))
                    .setRangingMode(OobInitiatorRangingConfig.RANGING_MODE_AUTO)
                    .setSecurityLevel(OobInitiatorRangingConfig.SECURITY_LEVEL_BASIC).build();
            ranging=manager.createRangingSession(context.getMainExecutor(),new RangingSession.Callback() {
                public void onOpened() { if (transport==link) sink.status("正在协商 "+capabilities); }
                public void onOpenFailed(int reason) { restart(link,"协商失败 "+reason); }
                public void onClosed(int reason) { restart(link,"会话结束 "+reason); }
                public void onStarted(RangingDevice d,int tech) {
                    FusionEngine.Source src=source(tech);
                    if (transport==link && src!=null) sink.status("系统测距 · "+src.text);
                }
                public void onStopped(RangingDevice d,int tech) {
                    if (transport==link) sink.status("等待测距恢复");
                }
                public void onResults(RangingDevice d,RangingData data) {
                    if (transport!=link || base || data==null) return;
                    RangingMeasurement distance=data.getDistance();
                    FusionEngine.Source src=source(data.getRangingTechnology());
                    if (distance==null || src==null || distance.getConfidence()==RangingMeasurement.CONFIDENCE_LOW) return;
                    double sigma=src==FusionEngine.Source.UWB ? .14 : src==FusionEngine.Source.CS ? .45 :
                            src==FusionEngine.Source.RTT ? .90 : 3.5;
                    if (distance.getConfidence()!=RangingMeasurement.CONFIDENCE_HIGH) sigma*=2.5;
                    long ns=data.getTimestampMillis()*1000000L;
                    if (!FusionEngine.recent(SystemClock.elapsedRealtimeNanos(),ns,.80)) return;
                    if (src==FusionEngine.Source.UWB && distance.getMeasurement()<30
                            && distance.getConfidence()==RangingMeasurement.CONFIDENCE_HIGH) {
                        RangingMeasurement az=data.getAzimuth(), el=data.getElevation();
                        if (az!=null && el!=null && az.getConfidence()==RangingMeasurement.CONFIDENCE_HIGH
                                && el.getConfidence()==RangingMeasurement.CONFIDENCE_HIGH) {
                            double[] ray=FusionEngine.uwbRay(az.getMeasurement(),el.getMeasurement());
                            if (ray!=null) { sink.bearing(ns,distance.getMeasurement(),sigma,ray); return; }
                        }
                    }
                    sink.sample(src,ns,distance.getMeasurement(),sigma);
                }
            });
            int role=base ? RangingPreference.DEVICE_ROLE_RESPONDER : RangingPreference.DEVICE_ROLE_INITIATOR;
            ranging.start(new RangingPreference.Builder(role,config).build());
        } catch (RuntimeException ex) { restart(link,"系统未接受测距请求"); }
    }

    private final class Transport implements TransportHandle {
        final Socket connection;
        final DataInputStream in;
        final DataOutputStream out;
        final ExecutorService writer=Executors.newSingleThreadExecutor();
        boolean reading;
        Transport(Socket s,DataInputStream in,DataOutputStream out) {
            connection=s; this.in=in; this.out=out;
        }
        public synchronized void registerReceiveCallback(Executor executor,ReceiveCallback cb) {
            if (reading) return;
            reading=true;
            new Thread(() -> {
                try {
                    while (active && !connection.isClosed()) {
                        int n=in.readInt();
                        if (n<=0 || n>65536) throw new IOException();
                        byte[] data=new byte[n];
                        in.readFully(data);
                        executor.execute(() -> { if (!connection.isClosed()) cb.onReceiveData(data); });
                    }
                } catch (IOException | RuntimeException ex) {
                    ui.post(() -> restart(this,"对端断开"));
                }
            },"ranging-receive").start();
        }
        public synchronized void sendData(byte[] data) {
            if (writer.isShutdown()) return;
            byte[] payload=data.clone();
            writer.execute(() -> {
                try { out.writeInt(payload.length); out.write(payload); out.flush(); }
                catch (IOException ex) { ui.post(() -> restart(this,"协商传输中断")); }
            });
        }
        public synchronized void close() {
            writer.shutdownNow();
            closeQuietly(connection);
        }
    }

    private void restart(Transport old,String why) {
        if (!active || transport!=old) return;
        release();
        sink.status(why+"，5 秒后重试");
        ui.postDelayed(this::connect,5000);
    }
    private static void closeQuietly(Closeable s) {
        if (s!=null) try { s.close(); } catch (IOException ignored) {}
    }
    private void release() {
        Transport old=transport; transport=null;
        if (old!=null) old.close();
        closeQuietly(server); closeQuietly(socket);
        if (ranging!=null) {
            try { ranging.close(); } catch (RuntimeException ignored) {}
            ranging=null;
        }
    }
    @Override public void close() {
        active=false;
        ui.removeCallbacksAndMessages(null);
        release();
        if (manager!=null) try { manager.unregisterCapabilitiesCallback(listener); } catch (RuntimeException ignored) {}
    }
}
