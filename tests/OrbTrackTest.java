package com.robot999.dgps;

import java.util.Arrays;

/** Synthetic post-JNI trajectory replay. Does not mock a metric scale for monocular mode. */
public final class OrbTrackTest {
    private static final long START=10_000_000_000L, STEP=100_000_000L;
    private static final double Q=Math.sqrt(.5);
    private static double[] pose(double x) {
        // Camera optical +Z faces local +Y. Camera +X faces right.
        return new double[]{2,1,5,3,17,64,390,x,2,1.7,-Q,0,0,Q};
    }
    private static OrbTrack.Sample at(OrbTrack track,int i,double[] p,boolean calibrated) {
        long t=START+i*STEP;
        return track.update(t+25_000_000,t,t,p,calibrated);
    }
    private static void relative() {
        OrbTrack mono=new OrbTrack(false);
        double[] p=pose(1);
        p[1]=0;
        OrbTrack.Sample s=null;
        for(int i=0;i<12;i++) s=at(mono,i,p,true);
        assert s.fix.measured() && s.fix.y==1.7 && Double.isNaN(s.fix.sigma);
        assert !s.canRegister() && !s.canAnchor() && !s.metric;
        String json=s.json(true);
        assert json.contains("\"session_ns\":"+START+",");
        assert json.contains("\"registered\":false") && json.contains("\"metric\":false");
        assert !json.contains("NaN") && json.contains("\"twc\":[");
        OrbTrack vio=new OrbTrack(true);
        for(int i=0;i<12;i++) assert !at(vio,i,p,true).fix.usable();
        p[1]=1;
        assert !at(vio,12,p,false).canRegister();
        assert !at(vio,13,p,false).canRegister();
        s=at(vio,14,p,false);
        assert s.canRegister() && !s.canAnchor();
        assert s.fix.y==2 && Math.abs(s.fix.yaw)<1e-9;
        p=pose(1);
        p[10]=0; p[13]=1;
        s=at(vio,15,p,true);
        assert s.canRegister() && !s.canAnchor() && Double.isNaN(s.fix.yaw);
        assert !s.json(false).contains("NaN");
        java.util.Deque<VioTracker.Fix> vertical=new java.util.ArrayDeque<>();
        for(int i=16;i<=25;i++) vertical.add(at(vio,i,p,true).fix);
        assert VioScale.stationary(vertical,START+25*STEP)==null;
        assert VioScale.stationary(vertical,START+25*STEP,false)!=null;
    }
    private static void failures() {
        for(int fault=0;fault<12;fault++) {
            OrbTrack track=new OrbTrack(true);
            for(int i=0;i<5;i++) at(track,i,pose(1),true);
            double[] p=pose(1);
            long ns=START+5*STEP,age=20_000_000;
            switch(fault) {
                case 0:p[0]=3; Arrays.fill(p,7,14,Double.NaN); break;
                case 1:p[0]=4; break;
                case 2:p[1]=0; break;
                case 3:p[2]++; break;
                case 4:p[3]++; break;
                case 5:p[5]=8; break;
                case 6:p[7]=Double.NaN; break;
                case 7:p[10]=0; break;
                case 8:p[8]=19; break;
                case 9:age=360_000_000; break;
                case 10:ns+=500_000_000; break;
                case 11:p[0]=1; break;
            }
            OrbTrack.Sample s=track.update(ns+age,ns,ns,p,true);
            assert !s.canRegister() && !s.canAnchor() && !s.fix.measured():fault;
            assert track.segment==1:fault;
            assert !s.json(true).contains("NaN") && !s.json(true).contains("\"twc\"");
            assert !at(track,11,pose(1),true).canRegister();
            try { at(track,11,pose(1),true); throw new AssertionError("duplicate"); }
            catch(IllegalArgumentException expected) {}
            try { at(track,12,new double[13],true); throw new AssertionError("size"); }
            catch(IllegalArgumentException expected) {}
        }
    }
    private static void registration() {
        OrbTrack track=new OrbTrack(true);
        VioAlignment a=new VioAlignment();
        FusionEngine fusion=new FusionEngine();
        OrbTrack.Sample s=null;
        for(int i=0;i<=40;i++) {
            s=at(track,i,pose(.1*i),true);
            if(!s.canRegister()) continue;
            assert s.canAnchor();
            VioTracker.Fix f=s.fix;
            if(i%5==0) a.pair(f.ns,f.x,f.y,8,16-f.x,.08);
            double[] en=a.project(f.x,f.y,f.sigma);
            if(en!=null) {
                assert Math.abs(en[0]-8)<1e-6 && Math.abs(en[1]-(16-f.x))<1e-6;
                assert fusion.vio(f.ns,en[0],en[1],en[2]);
            } else assert !fusion.vioAnchor();
        }
        assert a.ready() && fusion.vioAnchor() && fusion.measured() && !fusion.hasHeight();
        assert s.json(a.ready()).contains("\"registered\":true");
        double[] p=pose(4); p[3]++;
        if(at(track,41,p,true).segment!=s.segment) {
            a.reset(); fusion.disconnectVio();
        }
        assert !a.ready() && fusion.snapshot(START+41*STEP)==null;
        // Turning the camera +Z toward world +X should yield a clockwise right turn.
        OrbTrack az=new OrbTrack(true);
        p=pose(1); p[10]=0; p[11]=Q;
        for(int i=0;i<4;i++) s=at(az,i,p,true);
        assert Math.abs(s.fix.yaw+Math.PI/2)<1e-8;
        a.anchor(s.fix.x,s.fix.y,s.fix.yaw,10,11,90);
        double[] en=a.project(2,2,.2);
        assert Math.abs(en[0]-11)<1e-8 && Math.abs(en[1]-11)<1e-8;
    }
    public static void main(String[] args) {
        if(args.length>0 && args[0].equals("--jsonl")) {
            for(boolean inertial:new boolean[]{false,true}) {
                OrbTrack track=new OrbTrack(inertial);
                for(int i=0;i<10;i++) {
                    double[] p=pose(.1*i);
                    if(!inertial) p[1]=0;
                    if(i==5) { p[0]=4; Arrays.fill(p,7,14,Double.NaN); }
                    OrbTrack.Sample s=at(track,i+(inertial?10:0),p,inertial);
                    System.out.println(s.json(inertial));
                }
            }
            return;
        }
        relative(); failures(); registration();
        System.out.println("[PASS] ORB Twc: scale gates, heading, 12 invalidation cases, DD alignment, EKF handoff");
    }
}
