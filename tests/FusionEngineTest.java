package com.robot999.dgps;

import java.util.Collections;
import static com.robot999.dgps.FusionEngine.Source.*;
import static com.robot999.dgps.RawGnssTypes.*;

public final class FusionEngineTest {
    static final long S=1000000000L, T=80*S;
    private static GnssEpoch epoch(double tow) {
        return new GnssEpoch(3,tow,1000,0,false,0,0,0, Collections.emptyList());
    }
    private static void links() {
        AuxFrame b=new AuxFrame(23,17,AuxFrame.AWARE|AuxFrame.BLE,1003.4,30,120,10,3,4,.4);
        byte[] bytes=b.encode();
        AuxFrame copy=AuxFrame.decode(bytes,bytes.length);
        assert copy!=null && copy.hasFix() && copy.flags==b.flags && copy.seq==17 && copy.session==23;
        assert copy.age==.4 && copy.pressure==1003.4;
        bytes[11]^=1;
        assert AuxFrame.decode(bytes,bytes.length)==null && AuxFrame.decode(bytes,bytes.length-1)==null;
        assert DgpsFrameCodec.decodeBinary(bytes,300)==null;
        EpochMatcher pair=new EpochMatcher();
        assert pair.offer(true,epoch(604799.97),T)==null;
        assert pair.offer(false,epoch(.01),T+20000000)!=null;
        assert pair.offer(true,epoch(604799.97),T+30000000)==null;
        assert pair.offer(false,epoch(1.01),T+S)==null;
        assert pair.offer(true,epoch(.97),T+S+10000000)!=null;
        assert pair.offer(true,epoch(1.97),T+2*S)==null;
        assert pair.offer(false,epoch(3.01),T+3*S)==null;
        assert pair.offer(true,epoch(2.97),T+3*S+10000000)!=null;
        assert pair.offer(true,epoch(Double.NaN),T+4*S)==null;
    }

    private static void indoor() {
        FusionEngine f=new FusionEngine();
        assert !f.range(UWB,T,1,.1) && f.snapshot(T)==null;
        assert !f.optical(T,.97,.10,null) && f.snapshot(T)==null;
        f.origin(T,2,0,0);
        assert !f.measured() && f.snapshot(T).grade==PrecisionGrade.DEGRADED;
        f.motion(T+S/5,0,0,0,.02,true,0);
        assert f.range(UWB,T+S/4,1.82,.1);
        BaselineSolution s=f.snapshot(T+S/4);
        assert s.eastM<1.99 && s.eastM>1.82 && Math.abs(s.northM)<1e-9;
        assert s.covEnu[0][0]<s.covEnu[1][1];
        assert !f.range(UWB,T+S/4,1.82,.1);
        assert !f.range(RSSI,T+S/4,8,6);
        assert !f.range(CS,T+S/2,40,.02) && f.rejected==1;
        assert !f.range(RTT,T+S/2,Double.NaN,.1);
        assert f.range(RTT,T+S/2,2,.8);
        assert !f.range(ACOUSTIC,T+S/2,2,.2) : "reject acoustic during inferred motion";
        FusionEngine stationary = new FusionEngine();
        stationary.origin(T,2,0,0);
        assert stationary.range(ACOUSTIC,T+S/2,2,.2);
        assert f.range(OPTICAL,T+S/2,2,.11);
        assert f.snapshot(T+7*S)==null;
        assert f.optical(T+8*S,2,.09,new double[]{0,-1,0});
        s=f.snapshot(T+8*S);
        assert f.measured() && s.northM==2 && s.eastM==0 && s.grade==PrecisionGrade.DEGRADED;
        assert !f.optical(T+8*S+S/4,20,.1,new double[]{1,0,0});
        assert f.snapshot(T+9*S).northM>1.9;
        assert !f.range(RTT,T+7*S,2,.3);
        assert f.snapshot(T+15*S)==null;
    }

    private static void pressure() {
        FusionEngine f=new FusionEngine();
        f.baseBarometer(T,1000);
        f.barometer(T,1001);
        f.origin(T,0,2,.5);
        for (int k=1;k<=30;k++) {
            long t=T+k*S/10;
            if (k%5==0) f.baseBarometer(t,1000);
            f.barometer(t,1000.88);
        }
        BaselineSolution s=f.snapshot(T+3*S);
        assert s.upM>1.12 && s.upM<1.8 : s.upM;
        assert f.features().contains("差压");
        for (int k=31;k<=53;k++) f.barometer(T+k*S/10,1000.88);
        assert f.features().contains("单机气压");
        assert f.snapshot(T+7*S)==null;
    }

    private static void fallback() {
        FusionEngine f=new FusionEngine();
        AuxFrame b=new AuxFrame(1,1,0,1000,0,179.99999,30,3,4,.3);
        assert f.system(T,b,0,-179.99999,31,2,3,false);
        BaselineSolution s=f.snapshot(T);
        assert s.eastM>2.22 && s.eastM<2.23 && s.upM==1;
        assert s.grade==PrecisionGrade.DEGRADED && s.r95HorizontalM>5;
        assert !f.system(T,b,0,-179.99999,31,2,3,false);
        assert !f.system(T+S,b,0,100,31,2,3,false);
        assert f.optical(T+2*S,1,.09,new double[]{-1,0,0});
        assert Math.abs(f.snapshot(T+2*S).eastM-1)<.01;
        assert !f.system(T+3*S,b,0,-179.99999,31,2,3,false);
        f.speed(T+3*S,1,90,.1);
        for (int i=1;i<=50;i++) f.motion(T+3*S+i*S/50,0,0,0,.02,true,0);
        assert f.snapshot(T+4*S).velEastMps>.45 : "quiet is not stopped";
        assert !f.features().contains("零速");
        f.origin(T+5*S,1,0,0);
        f.speed(T+5*S,0,Double.NaN,.08);
        f.motion(T+5*S+S/50,.015,.01,0,.02,true,.01);
        assert f.features().contains("零速");
        assert f.snapshot(T+12*S)==null;
    }
    private static void uwbAndHeight() {
        FusionEngine f=new FusionEngine();
        double[] ray=FusionEngine.uwbRay(30,0);
        assert Math.abs(ray[0]-.5)<1e-8 && ray[1]==0 && ray[2]<-.86;
        assert FusionEngine.uwbRay(150,0)==null && FusionEngine.uwbRay(Double.NaN,0)==null;
        assert !f.directional(UWB_VECTOR,T,1,.15,null) && !f.measured();
        assert f.directional(UWB_VECTOR,T+S,1,.15,new double[]{1,0,0});
        assert f.hasHeight() && f.snapshot(T+S).eastM==-1 && f.mode().contains("UWB");
        assert f.snapshot(T+8*S)==null;
        AuxFrame b=new AuxFrame(1,1,0,Double.NaN,30,120,Double.NaN,4,Double.NaN,.1);
        assert f.system(T+9*S,b,30,120,30,4,5,false) && !f.hasHeight();
    }

    public static void main(String[] args) {
        links(); indoor(); pressure(); fallback(); uwbAndHeight();
        System.out.println("[PASS] Fusion: peer CRC, week crossover, duplicate/lost data, range observability, pressure, vision, motion, expiry");
    }
}
