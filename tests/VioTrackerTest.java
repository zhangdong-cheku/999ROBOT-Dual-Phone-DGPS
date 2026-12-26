package com.robot999.dgps;

import java.util.*;
import java.nio.file.*;
import java.io.*;
import static com.robot999.dgps.VioMap.*;
import static com.robot999.dgps.VioTracker.State.*;

/** Sensor isolation, unobservability boundaries and persistent map recovery. */
public final class VioTrackerTest {
    static final long T=90_000_000_000L,D=100_000_000L;
    static final Feature[] blank=new Feature[0];
    // A moving window over 2.8 m of previously unseen ground. Only optical points,
    // IMU orientation and timestamps enter the tracker. Neither GPS nor an artificial target.
    private static Feature[] view(double x,double a,int seed) {
        double c=Math.cos(a),s=Math.sin(a);
        Random r=new Random(seed);
        List<Feature> data=new ArrayList<>();
        for(int i=0;i<950;i++) {
            double u=3*r.nextDouble()-.5-x,v=.7*r.nextDouble()-.35;
            long[] bits={r.nextLong(),r.nextLong(),r.nextLong(),r.nextLong()};
            if(Math.abs(u)<.28 && Math.abs(v)<.21)
                data.add(new Feature(c*u+s*v,-s*u+c*v,bits));
        }
        return data.toArray(new Feature[0]);
    }
    private static VioImu.Pose imu(double a) { return new VioImu.Pose(a,0,0); }
    private static void tracker() throws IOException {
        VioMap map=new VioMap();
        VioTracker f=new VioTracker(.42,map,true);
        assert !f.update(T,imu(0),blank).usable() && map.size()==0;
        long t=T+D;
        assert f.update(t,imu(0),view(0,0,45)).state==INIT && map.size()==0;
        int valid=0;
        double max=0;
        for(int i=1;i<=100;i++) {
            t+=D;
            double x=.02*i,a=.15*Math.sin(i*.07);
            VioTracker.Fix q=f.update(t,imu(a+.0001*i),view(x,a,45));
            assert q.measured() : i+" "+q.state;
            max=Math.max(max,Math.hypot(q.x-x,q.y));
            valid++;
        }
        assert map.size()>10 && max<.04;
        int size=map.size();
        assert f.update(t+D,imu(.1),blank).state==COAST;
        assert f.update(t+2*D,imu(.1),blank).state==COAST;
        assert !f.update(t+4*D,imu(.1),blank).usable();
        assert !f.update(t+6*D,imu(.1),view(1,.1,99)).usable();
        assert !f.update(t+7*D,imu(.1),view(1,.1,99)).usable();
        assert map.size()==size;
        assert f.update(t+8*D,imu(.1),view(.55,.1,45)).state==VERIFY;
        VioTracker.Fix relock=f.update(t+9*D,imu(.1),view(.55,.1,45));
        assert relock.state==RELOCALIZED && Math.abs(relock.x-.55)<.035;
        assert !f.update(t+9*D,imu(.1),view(.55,.1,45)).measured();
        VioTracker.Fix gap=f.update(t+30*D,imu(0),view(1,0,45));
        assert gap.state==VERIFY && !gap.usable();
        assert f.update(t+31*D,imu(.5),view(1,0,45)).state==VERIFY : "gyro disagreement must veto";
        System.out.printf(Locale.US,"VIO without GPS/beacon: %d frames, %d keys, peak %.4f m, dropout rejected and restored%n",
                valid,size,max);
        Path tmp=Files.createTempFile("robot-vio-",".vmap");
        try {
            VioStore saved=new VioStore(map,"test rear",.42,500,500);
            saved.save(tmp.toFile());
            VioStore loaded=VioStore.open(tmp.toFile());
            assert loaded.compatible("test rear",.42,500,500);
            assert !loaded.compatible("wrong",.42,500,500);
            assert !loaded.compatible("test rear",.43,500,500);
            assert !loaded.compatible("test rear",.42,520,500);
            VioTracker readOnly=new VioTracker(.42,loaded.map,false);
            assert !readOnly.update(T,imu(0),view(.55,-.2,45)).usable();
            VioTracker.Fix cold=readOnly.update(T+D,imu(0),view(.55,-.2,45));
            assert cold.state==RELOCALIZED && Math.abs(cold.x-.55)<.035;
            for(int i=1;i<=30;i++) readOnly.update(T+D+i*D,imu(0),view(.55+i*.02,-.2,45));
            assert loaded.map.size()==size && readOnly.revision==0;
            byte[] data=Files.readAllBytes(tmp);
            for(int i:new int[]{7,data.length/2,data.length-1}) {
                byte[] bad=data.clone();bad[i]^=1;Files.write(tmp,bad);
                try { VioStore.open(tmp.toFile());throw new AssertionError("damaged VIO accepted"); }
                catch(IOException expected) {}
            }
        } finally { Files.deleteIfExists(tmp); }
    }
    static void registered() {
        VioAlignment a=new VioAlignment();
        assert a.project(1,0,.1)==null;
        a.anchor(.5,.5,0,14,30,90);
        double[] ne=a.project(.5,1.5,.1);
        assert Math.abs(ne[0]-15)<1e-8 && Math.abs(ne[1]-30)<1e-8;
        a.reset();
        for(int i=0;i<8;i++) assert !a.pair(T+i*D,0,0,14,30,.05);
        a.reset();
        for(int i=0;i<8;i++) assert !a.pair(T+i*D,i*.6,0,14,30-1.2*i*.6,.07);
        assert !a.ready();
        a.reset();
        for(int i=0;i<8;i++) a.pair(T+i*D,i*.6,0,14,30-i*.6,.07);
        assert a.ready() && !a.manual();
        double[] pos=a.project(.5,1,.08);
        assert Math.abs(pos[0]-15)<1e-8 && Math.abs(pos[1]-29.5)<1e-8;
        FusionEngine f=new FusionEngine();
        for(int i=0;i<110;i++) {
            long t=T+i*D;
            assert f.vio(t,pos[0]+.01*i,pos[1],pos[2]);
            assert f.snapshot(t)!=null && f.vioAnchor() && f.measured() && !f.hasHeight();
            assert f.mapEligible(false) && f.snapshot(t).grade==RawGnssTypes.PrecisionGrade.DEGRADED;
        }
        assert !f.vio(T+109*D,15,29,.08);
        assert f.snapshot(T+116*D)==null;
        assert f.vio(T+120*D,15,29,.08);
        f.disconnectVio(); assert f.snapshot(T+121*D)==null;
        System.out.println("[PASS] VIO control point, DD frame fit, scale mismatch, unregistered, expiry and >10s gap");
    }
    private static void scale() {
        Deque<VioTracker.Fix> q=new ArrayDeque<>();
        for(int i=0;i<10;i++) q.add(new VioTracker.Fix(TRACK,T+i*D,i*.001,2,0,.1,30,100,2,0,0,""));
        assert Math.abs(VioScale.stationary(q,T+10*D)[0]-.0045)<1e-8;
        assert VioScale.stationary(q,T+13*D)==null;
        q.add(new VioTracker.Fix(COAST,T+10*D,.01,2,0,.1,0,0,2,0,0,""));
        assert VioScale.stationary(q,T+10*D)==null;
        q.removeLast();
        q.add(new VioTracker.Fix(TRACK,T+10*D,.06,2,0,.1,30,100,2,0,0,""));
        assert VioScale.stationary(q,T+10*D)==null;
    }
    public static void main(String[] args) throws IOException { tracker();registered();scale(); }
}
