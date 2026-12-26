package com.robot999.dgps;

import java.io.*;
import java.nio.ByteBuffer;
import java.util.Locale;
import java.util.Random;

/**
 * MicroGPS PGM intensities as a static planar surface. Pixel size, direction,
 * exposure, camera height, acceleration and angular rate are ALL simulated.
 * No crop pose or ground truth is passed to the tracker or saved map.
 */
public final class VioTextureReplay {
    private static final int W=480,H=360,SW=1288,SH=964;
    private static final double HEIGHT=.4,F=400,STEP=HEIGHT/F,OMEGA=Math.PI*.5;
    private static final long NS=2_000_000_000L, DT=10_000_000L;
    private static final int LAST=40;

    private static final class Pose {
        final double x,y,yaw;
        Pose(double x,double y,double yaw) {this.x=x; this.y=y; this.yaw=yaw;}
    }
    private static Pose truth(double t) {
        double a=1-Math.cos(OMEGA*t);
        return new Pose(.32*a,.05*(1-Math.cos(2*OMEGA*t)),.20*a);
    }
    private static void sample(VioImu imu,int i,Random noise,boolean moving) {
        double phase=OMEGA*i*.01;
        double yaw=moving?.20*(1-Math.cos(phase)):0;
        double ax=moving?.32*OMEGA*OMEGA*Math.cos(phase):0;
        double ay=moving?.20*OMEGA*OMEGA*Math.cos(2*phase):0;
        double wz=moving?.20*OMEGA*Math.sin(phase):0;
        long t=NS+i*DT;
        double c=Math.cos(yaw),s=Math.sin(yaw);
        imu.accel(t,c*ax+s*ay+.025*noise.nextGaussian(),-s*ax+c*ay+.025*noise.nextGaussian(),
                9.80665+.025*noise.nextGaussian());
        imu.gyro(t,.001*noise.nextGaussian(),.001*noise.nextGaussian(),.004+wz+.001*noise.nextGaussian());
    }
    private static VioFeatures.Point[] view(byte[] src,Pose pose,Random noise,double gain) {
        ByteBuffer image=ByteBuffer.allocate(W*H);
        double c=Math.cos(pose.yaw),s=Math.sin(pose.yaw);
        for(int v=0;v<H;v++) for(int u=0;u<W;u++) {
            double dx=u-(W-1)*.5,dy=(H-1)*.5-v;
            double x=(SW-1)*.5+(pose.x-.32)/STEP+c*dx-s*dy;
            double y=(SH-1)*.5-pose.y/STEP-s*dx-c*dy;
            assert x>=0 && y>=0 && x<SW-1 && y<SH-1;
            int p=(int)y*SW+(int)x;
            double a=x-(int)x,b=y-(int)y;
            double gray=(1-b)*((1-a)*(src[p]&255)+a*(src[p+1]&255))
                    +b*((1-a)*(src[p+SW]&255)+a*(src[p+SW+1]&255));
            int q=(int)Math.round(gain*gray+(1-gain)*105+noise.nextGaussian()*2.5);
            image.put((byte)Math.max(0,Math.min(255,q)));
        }
        image.flip();
        return VioFeatures.detect(image,W,H,W,1);
    }
    private static VioMap.Feature[] ground(VioFeatures.Point[] image,VioImu.Pose imu,double height) {
        return VioTracker.project(image,imu,0,F,F,(W-1)*.5,(H-1)*.5,height);
    }

    private static final class Stats {
        int total,pairs,pairMatches,pairInliers,measured,coast,loops,maps,keys,cold,wrong,wrongProposals;
        double error2,yaw2,pairError2,maxError,coldError2,miscalibratedError2;
        int miscalibratedCount;
        void trial(byte[] ground,byte[] distractor,int seed) throws IOException {
            Random noise=new Random(seed);
            VioImu imu=new VioImu();
            VioTracker tracker=new VioTracker(HEIGHT,new VioMap(),true);
            // Process identical images with an incorrect mounting height as a paired control.
            VioTracker badHeight=new VioTracker(HEIGHT*1.10,new VioMap(),true);
            VioMap.Frame prev=null;
            for(int i=-60;i<=10*LAST;i++) {
                sample(imu,i,noise,i>0);
                if(i<0 || i%10!=0) continue;
                long t=NS+i*DT;
                Pose actual=truth(.01*i);
                VioImu.Pose pose=imu.pose(t);
                assert pose!=null;
                VioFeatures.Point[] image=view(ground,actual,noise,.96+.12*Math.cos(i*.07));
                VioMap.Feature[] p=ground(image,pose,HEIGHT);
                VioTracker.Fix fix=tracker.update(t,pose,p);
                VioTracker.Fix check=badHeight.update(t,pose,ground(image,pose,HEIGHT*1.10));
                if(i>0) {
                    total++;
                    // This independent, truth-referenced pair evaluation does not enter VioTracker.
                    VioMap.Match m=VioMap.match(prev,p);
                    if(m!=null) {
                        pairs++; pairMatches+=m.pairs; pairInliers+=m.inliers;
                        pairError2+=sq(m.x-actual.x)+sq(m.y-actual.y);
                    }
                    if(fix.measured()) {
                        measured++;
                        if(check.measured()) {
                            miscalibratedCount++;
                            miscalibratedError2+=sq(check.x-actual.x)+sq(check.y-actual.y);
                        }
                        double e=Math.hypot(fix.x-actual.x,fix.y-actual.y);
                        error2+=sq(e); maxError=Math.max(maxError,e);
                        yaw2+=sq(Math.toDegrees(Math.IEEEremainder(fix.yaw-actual.yaw,2*Math.PI)));
                    } else if(fix.state==VioTracker.State.COAST) coast++;
                    if(fix.state==VioTracker.State.LOOP) loops++;
                }
                prev=new VioMap.Frame(actual.x,actual.y,actual.yaw,p);
            }
            if(tracker.map.size()==0) return;
            keys+=tracker.map.size(); maps++;
            ByteArrayOutputStream storage=new ByteArrayOutputStream();
            tracker.map.write(storage);
            // Separate cold starts: no old feature track, IMU, or map object may survive.
            for(int attempt=0;attempt<2;attempt++) {
                VioMap loaded=VioMap.read(new ByteArrayInputStream(storage.toByteArray()));
                VioTracker coldStart=new VioTracker(HEIGHT,loaded,false);
                VioImu restarted=new VioImu();
                boolean mismatch=attempt==0,proposed=false;
                Pose actual=new Pose(.389,.086,.82);
                for(int i=-60;i<=20;i++) {
                    sample(restarted,i,noise,false);
                    if(i<0 || i%10!=0) continue;
                    long t=NS+i*DT;
                    VioImu.Pose pose=restarted.pose(t);
                    VioMap.Feature[] p=ground(view(mismatch?distractor:ground,actual,noise,.86+i*.002),pose,HEIGHT);
                    VioTracker.Fix fix=coldStart.update(t,pose,p);
                    if(fix.state==VioTracker.State.VERIFY) proposed=true;
                    if(fix.measured()) {
                        assert i>0 && proposed && fix.state==VioTracker.State.RELOCALIZED;
                        if(mismatch) wrong++;
                        else {
                            cold++;
                            coldError2+=sq(fix.x-actual.x)+sq(fix.y-actual.y);
                        }
                        break;
                    }
                }
                if(mismatch && proposed) wrongProposals++;
                assert loaded.size()==tracker.map.size();
            }
        }

        private static double sq(double x) { return x*x; }
        private static double rms(double sum,int n) { return n==0?Double.NaN:Math.sqrt(sum/n); }
        void report(String name,int trials) {
            System.out.printf(Locale.US,
                "%s | pairs %d/%d inliers %d/%d pair_RMSE %.3f mm | measured %d/%d coast %d loops %d RMSE %.3f mm max %.3f mm yaw_RMSE %.3f deg | maps %d/%d keys %d cold %d/%d cold_RMSE %.3f mm wrong %d/%d proposals %d%n",
                name,pairs,total,pairInliers,pairMatches,1000*rms(pairError2,pairs),
                measured,total,coast,loops,1000*rms(error2,measured),1000*maxError,rms(yaw2,measured),
                maps,trials,keys,cold,maps,1000*rms(coldError2,cold),wrong,maps,wrongProposals);
            System.out.printf(Locale.US,"%s | calibration control (+10%% height) paired %d/%d RMSE %.3f mm%n",
                    name,miscalibratedCount,measured,1000*rms(miscalibratedError2,miscalibratedCount));
            assert measured>=total*.90 && maps==trials && rms(error2,measured)<.02 && wrong==0;
            assert cold>=.8*maps && rms(coldError2,cold)<.03;
        }
    }
    public static void main(String[] args) throws IOException {
        int n=Integer.parseInt(args[0]);
        byte[] a=new byte[SW*SH], b=new byte[SW*SH];
        DataInputStream in=new DataInputStream(new BufferedInputStream(System.in));
        Stats asphalt=new Stats(),carpet=new Stats();
        for(int i=0;i<n;i++) {
            in.readFully(a); in.readFully(b);
            asphalt.trial(a,b,5723+i);
            carpet.trial(b,a,9711+i);
        }
        System.out.println("MicroGPS texture patches only. Synthetic 1 mm/px, 0.4 m lens, 10 Hz crops and 100 Hz IMU.");
        asphalt.report("asphalt",n);
        carpet.report("carpet",n);
    }
}
