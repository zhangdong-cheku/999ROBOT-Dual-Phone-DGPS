package com.robot999.dgps;

import java.util.Locale;
import static com.robot999.dgps.FusionEngine.Source.*;

public final class RobustFusionTest {
    public static void main(String[] args) {
        long t=100_000_000_000L, s=1_000_000_000L;
        FusionEngine f=new FusionEngine();
        AuxFrame b=new AuxFrame(1,1,0,1001,30,120,10,2,3,.1);
        assert f.system(t,b,30,120,10,2,3,false);
        assert !f.mapEligible(true);
        assert !f.system(t+s,b,30,120.0005,10,8,9,true);
        assert f.system(t+s,b,30,120,10,2,3,false);
        assert !f.system(t+2*s,b,30,120.00032,10,2,3,false);
        assert f.snapshot(t+2*s).eastM==0;
        assert f.system(t+7*s,b,30,120,10,5,6,true);
        f.origin(t+8*s,2,0,0);
        assert !f.mapEligible(true);
        // 0.20 seconds later: F P F' plus 1.2*dt^3/3; 3.4-sigma glitch passes hard gate.
        double prior=.04*.04+.02*.2*.2+1.2*.2*.2*.2/3;
        double naive=prior*.5/(prior+.12*.12);
        assert f.range(UWB,t+8*s+s/5,2.50,.12);
        RawGnssTypes.BaselineSolution out=f.snapshot(t+8*s+s/5);
        assert f.downweighted==1 && out.eastM>2 && out.eastM-2<naive;
        assert out.covEnu[0][0]>0 && out.covEnu[1][1]>0;
        System.out.printf(Locale.US,"[PASS] Fallback and bounded update: isolated glitch, drift %.4f -> %.4f m%n",naive,out.eastM-2);
        f.origin(t+9*s,2,0,0);
        assert f.optical(t+9*s+s/5,2,.1,new double[]{-1,0,0});
        assert f.mapEligible(true) && !f.mapEligible(false);
        f.advance(t+10*s+s/3);
        assert !f.mapEligible(true);
    }
}
