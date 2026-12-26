package com.robot999.dgps;

import java.util.*;
import static com.robot999.dgps.SiteMap.Route;

public final class RouteMatcherTest {
    private static final Route main=new Route("E",.32,new double[][]{{-19,0},{0,0},{19,0}});
    private static final long T=50_000_000_000L, DT=200_000_000L;

    private static SiteMap map(boolean demo,Route... routes) {
        return new SiteMap("试验",demo,4096,3072,.01,2048,1536,.05,
                new double[]{120,30},Arrays.asList(routes));
    }
    private static RouteMatcher.Result point(RouteMatcher f,int i,double e,double n) {
        return f.update(T+i*DT,true,e,n,.7,0,.04,0,.04);
    }

    // Full visual position -> EKF -> matching. A deliberately misregistered
    // track demonstrates why the raw comparison must survive map activation.
    private static void cameraTrack() {
        FusionEngine f=new FusionEngine();
        RouteMatcher correct=new RouteMatcher(map(false,main));
        RouteMatcher wrong=new RouteMatcher(map(false,new Route("shifted",.32,
                new double[][]{{-19,.22},{19,.22}})));
        Random noise=new Random(473);
        int count=0;
        double raw=0, adjusted=0, misplaced=0;
        for(int i=0;i<90;i++) {
            long t=T+i*DT;
            double east=1.0+.008*i, north=.025*Math.sin(.2*i);
            double angle=.10*noise.nextGaussian();
            double dist=Math.hypot(east,north)+.04*noise.nextGaussian();
            assert f.optical(t,dist,.08,new double[]{-Math.cos(angle),-Math.sin(angle),0});
            RawGnssTypes.BaselineSolution s=f.snapshot(t);
            double[][] p=s.covEnu;
            RouteMatcher.Result a=correct.update(f.anchorTimestamp(),f.mapEligible(true),s.eastM,s.northM,
                    s.velEastMps,s.velNorthMps,p[0][0],p[0][1],p[1][1]);
            RouteMatcher.Result b=wrong.update(f.anchorTimestamp(),f.mapEligible(true),s.eastM,s.northM,
                    s.velEastMps,s.velNorthMps,p[0][0],p[0][1],p[1][1]);
            assert f.snapshot(t).northM==s.northM;
            if(a.matched() && b.matched()) {
                count++;
                raw+=Math.pow(s.eastM-east,2)+Math.pow(s.northM-north,2);
                adjusted+=Math.pow(a.east-east,2)+Math.pow(a.north-north,2);
                misplaced+=Math.pow(b.east-east,2)+Math.pow(b.north-north,2);
            }
        }
        System.out.printf(Locale.US,"Camera+EKF+map paired %d/90 RMSE raw %.4f, aligned %.4f, shifted %.4f m%n",
                count,Math.sqrt(raw/count),Math.sqrt(adjusted/count),Math.sqrt(misplaced/count));
        assert count>70 && adjusted<raw && misplaced>raw;
    }

    public static void main(String[] args) {
        cameraTrack();
        SiteMap m=map(false,main);
        assert m.px(2)==2248 && m.py(-1)==1636 && m.level==4 && m.columns(0)==16 && m.rows(1)==6;
        assert m.columns(4)==1 && m.rows(4)==1 && !m.contains(20.48,0);
        double[] xy=m.wgs84(9.64863,11.08524);
        assert Math.abs(xy[0]-120.0001)<1e-8 && Math.abs(xy[1]-30.0001)<1e-8;
        assert m.wgs84(0,16)==null;
        assert m.plausibleBase(120.00001,30.00001,4);
        assert !m.plausibleBase(120.002,30,4);
        for(Route bad:new Route[]{main,new Route("bad",1,new double[][]{{0,0},{1,16}}),
                new Route("bad",1,new double[][]{{0,0},{0,0}})}) {
            try { map(false,main,bad); throw new AssertionError(); }
            catch(IllegalArgumentException expected) {}
        }
        RouteMatcher f=new RouteMatcher(m);
        for(int i=0;i<20;i++) assert !point(f,0,1,.14).matched();
        assert !point(f,1,1,.14).matched();
        RouteMatcher.Result r=point(f,2,1,.14);
        assert r.matched() && r.east==1 && r.delta>0 && r.delta<.14 && r.north>0;
        assert !f.update(T+3*DT,false,1,.14,0,0,.04,0,.04).matched();
        assert !point(f,4,1,.14).matched();
        assert !point(f,5,1,.14).matched();
        assert point(f,6,1,.14).matched();
        assert !point(f,20,1,.14).matched();
        assert !point(f,21,1,.14).matched();
        assert !f.update(T+22*DT,true,1,.14,0,1,.04,0,.04).matched();
        assert !f.update(T+23*DT,true,1,.14,1,0,2,0,2).matched();
        assert !point(f,24,1,1.5).matched();
        for(RouteMatcher x:new RouteMatcher[]{
                new RouteMatcher(map(true,main)),
                new RouteMatcher(map(false,main,new Route("N",.32,new double[][]{{1,-11},{1,11}}))),
                new RouteMatcher(map(false,main,new Route("P",.32,new double[][]{{-19,.28},{19,.28}})))}) {
            for(int i=0;i<12;i++) assert !point(x,i,1,.14).matched();
        }
        RouteMatcher hz=new RouteMatcher(m);
        for(int i=0;i<4;i++) {
            long t=T+i*1_000_000_000L;
            assert hz.update(t,true,0,.11,0,0,.04,0,.04).matched()==(i>=2);
            assert !hz.update(t,false,0,.11,0,0,.04,0,.04).matched();
        }
        RouteMatcher vertical=new RouteMatcher(map(false,new Route("N",.32,new double[][]{{1,-11},{1,11}})));
        for(int i=0;i<3;i++) r=vertical.update(T+i*DT,true,1.1,2,0,1,.04,0,.04);
        assert r.matched() && r.north==2 && r.east>1 && r.east<1.1;
        // Deliberately include lateral deviations from the mapped centre, independent along-track noise.
        Random random=new Random(129);
        f.reset();
        int used=0;
        double raw=0,soft=0;
        for(int i=0;i<240;i++) {
            double e=-17+i*.14,n=.11*Math.sin(i*.09);
            double east=e+.18*random.nextGaussian(),north=n+.18*random.nextGaussian();
            r=point(f,i,east,north);
            if(r.matched()) {
                used++;
                assert r.delta<=.5 && r.east==east;
                raw+=Math.pow(east-e,2)+Math.pow(north-n,2);
                soft+=Math.pow(r.east-e,2)+Math.pow(r.north-n,2);
            }
        }
        System.out.printf(Locale.US,"Map paired %d/240 2D RMSE %.4f -> %.4f m%n",used,Math.sqrt(raw/used),Math.sqrt(soft/used));
        assert used>210 && soft<raw;
        System.out.println("[PASS] Map: ENU/tiles, WGS84, junction, ambiguity, duplicates, expiry, heading, demo, bounds");
    }
}
