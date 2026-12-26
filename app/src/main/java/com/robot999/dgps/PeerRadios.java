package com.robot999.dgps;

import android.Manifest;
import android.content.Context;
import android.content.pm.PackageManager;
import android.os.Build;
import java.util.*;
import static com.robot999.dgps.AuxFrame.*;

/** Keep optional wireless providers independent. Absence or failure of one must
 * not block the core, nor require both handsets to have the same Android version. */
final class PeerRadios {
    private final Context context;
    private final RadioSink destination;
    private final Map<Integer,String> states = new LinkedHashMap<>();
    private AutoCloseable platform;
    private AwareRange aware;
    private BleRange ble;
    private long id;
    private int enabled, generation;
    private String peer="";
    private final EnumMap<FusionEngine.Source,Long> platformSamples=new EnumMap<>(FusionEngine.Source.class);

    PeerRadios(Context c, RadioSink sink) { context=c; destination=sink; }
    private boolean has(String feature) { return context.getPackageManager().hasSystemFeature(feature); }
    private boolean granted(String p) { return context.checkSelfPermission(p)==PackageManager.PERMISSION_GRANTED; }
    private boolean wifi() { return has(PackageManager.FEATURE_WIFI_AWARE) && has(PackageManager.FEATURE_WIFI_RTT); }
    String inventory() {
        return "相机"+(has(PackageManager.FEATURE_CAMERA_ANY)?"✓":"缺")+"  Aware+RTT"+(wifi()?"✓":"缺")
            +"  BLE"+(has(PackageManager.FEATURE_BLUETOOTH_LE)?"✓":"缺")
            +"  "+(Build.VERSION.SDK_INT>=36 ? "系统测距 API✓" : "系统测距需 API 36");
    }
    String[] permissions(boolean base) {
        List<String> p=new ArrayList<>();
        if (Build.VERSION.SDK_INT>=36) p.add(Manifest.permission.RANGING);
        if (Build.VERSION.SDK_INT>=33 && wifi()) p.add(Manifest.permission.NEARBY_WIFI_DEVICES);
        if (Build.VERSION.SDK_INT>=31 && has(PackageManager.FEATURE_BLUETOOTH_LE)) {
            p.add(Manifest.permission.BLUETOOTH_CONNECT);
            p.add(base ? Manifest.permission.BLUETOOTH_ADVERTISE : Manifest.permission.BLUETOOTH_SCAN);
        }
        p.removeIf(this::granted);
        return p.toArray(new String[0]);
    }
    int capabilities(boolean base) {
        int flags=0;
        if (Build.VERSION.SDK_INT>=36 && granted(Manifest.permission.RANGING)) flags|=SYSTEM_RADIO;
        if (wifi() && (Build.VERSION.SDK_INT<33 || granted(Manifest.permission.NEARBY_WIFI_DEVICES))) flags|=AWARE;
        if (has(PackageManager.FEATURE_BLUETOOTH_LE) && (Build.VERSION.SDK_INT<31 ||
                (granted(Manifest.permission.BLUETOOTH_CONNECT) &&
                        granted(base ? Manifest.permission.BLUETOOTH_ADVERTISE : Manifest.permission.BLUETOOTH_SCAN)))) flags|=BLE;
        return flags;
    }
    void configure(boolean base, long session, String ip, int peerFlags) {
        int mask=capabilities(base) & peerFlags;
        if (id==session && peer.equals(ip) && enabled==mask) return;
        stop();
        id=session; peer=ip; enabled=mask;
        if (mask==0) { destination.status("未发现双方均已授权的测距硬件"); return; }
        if ((mask&SYSTEM_RADIO)!=0 && Build.VERSION.SDK_INT>=36) {
            try { platform=Api36.open(context,base,id,ip,callback(SYSTEM_RADIO)); }
            catch (RuntimeException | LinkageError e) { callback(SYSTEM_RADIO).status("系统测距不可用"); }
        }
        if ((mask&AWARE)!=0) {
            try { aware=new AwareRange(context,base,id,callback(AWARE)); aware.start(); }
            catch (RuntimeException | LinkageError e) { callback(AWARE).status("RTT 不可用"); }
        }
        if ((mask&BLE)!=0) {
            try { ble=new BleRange(context,base,id,callback(BLE)); ble.start(); }
            catch (RuntimeException | LinkageError e) { callback(BLE).status("BLE 不可用"); }
        }
    }
    // Isolate Android 16 references from class verification on API 29-35.
    private static final class Api36 {
        static AutoCloseable open(Context c,boolean base,long id,String ip,RadioSink sink) {
            PlatformRange p=new PlatformRange(c,base,id,ip,sink);
            try { p.start(); return p; }
            catch (RuntimeException e) { p.close(); throw e; }
        }
    }
    private RadioSink callback(int kind) {
        int current=generation;
        return new RadioSink() {
            public void status(String s) {
                if (current!=generation) return;
                states.put(kind,s);
                destination.status(String.join(" · ",states.values()));
            }
            public void bearing(long ns,double meters,double sigma,double[] ray) {
                if (current==generation) destination.bearing(ns,meters,sigma,ray);
            }
            public void sample(FusionEngine.Source src,long ns,double meters,double sigma) {
                if (current!=generation) return;
                // The framework may negotiate the same physical radio as a legacy provider.
                if (kind==SYSTEM_RADIO) platformSamples.put(src,ns);
                else if (platformSamples.containsKey(src) && ns-platformSamples.get(src)<1600000000L) return;
                destination.sample(src,ns,meters,sigma);
            }
        };
    }
    boolean calibrate(double distance) { return ble!=null && ble.calibrate(distance); }
    void stop() {
        generation++; enabled=0; id=0; peer=""; states.clear(); platformSamples.clear();
        try { if (aware!=null) aware.stop(); } catch (RuntimeException ignored) {}
        try { if (ble!=null) ble.stop(); } catch (RuntimeException ignored) {}
        try { if (platform!=null) platform.close(); } catch (Exception ignored) {}
        aware=null; ble=null; platform=null;
    }
}
