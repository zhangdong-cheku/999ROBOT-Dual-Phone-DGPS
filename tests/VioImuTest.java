package com.robot999.dgps;

import java.util.Locale;
import java.util.Random;

/** SI units. Replays use the same time interpolation and projection as Camera2. */
public final class VioImuTest {
    private static final double G=9.80665;
    private static final long START=1_200_000_000L, STEP=10_000_000L;
    private static long at(int index) { return START+STEP*index; }

    private static void check(double actual,double expected,double tol) {
        assert Math.abs(actual-expected)<tol : actual+" vs "+expected;
    }

    private static void projection() {
        VioImu.Pose flat=new VioImu.Pose(1.2,0,0);
        // Physical vector along the floor is independent of yaw and image buffer orientation.
        double[][] uv={{.2,.3},{.3,-.2},{-.2,-.3},{-.3,.2}};
        for (int i=0;i<4;i++) {
            double[] xy=flat.ground(uv[i][0],uv[i][1],90*i,.6);
            check(xy[0],.12,1e-12); check(xy[1],-.18,1e-12);
        }
        VioImu.Pose tilt=new VioImu.Pose(0,0,0,0,.8,.6);
        check(tilt.ground(0,0,90,.6)[1],.8,1e-12);
        assert tilt.ground(-.65,0,90,.6)==null;
        assert new VioImu.Pose(0,0,0,0,0,-1).ground(0,0,90,.6)==null;
        assert new VioImu.Pose(0,0,0,.99,0,.1).ground(0,0,90,.6)==null;
        assert flat.ground(0,0,40,.6)==null;
        assert flat.ground(0,Double.NaN,0,.6)==null;
        assert flat.ground(0,0,0,-.1)==null;
        // Combined roll and pitch. Generate pinhole readings from known ground coordinates.
        double nx=.32, ny=.48, nz=Math.sqrt(1-nx*nx-ny*ny), h=.65;
        double s=Math.hypot(ny,nz);
        VioImu.Pose arbitrary=new VioImu.Pose(-2,0,0,nx,ny,nz);
        for (double r=-.1;r<=.25;r+=.05) for (double f=.10;f<.70;f+=.05) {
            double x=r*s-h*nx;
            double y=-r*nx*ny/s+f*nz/s-h*ny;
            double z=-r*nx*nz/s-f*ny/s-h*nz;
            double[] xy=arbitrary.ground(-x/z,y/z,0,h);
            check(xy[0],r,1e-12); check(xy[1],f,1e-12);
        }
    }

    private static void turn() {
        VioImu imu=new VioImu();
        assert imu.pose(at(0))==null;
        // Tilting the phone 30 degrees makes device z alone underestimate a pure yaw.
        double sy=.5, cz=Math.sqrt(.75), maxErr=0;
        final double rate=1.37;
        for(int i=0;i<=600;i++) {
            double w=i>50?rate:0;
            imu.gyro(at(i),.001,w*sy-.002,w*cz+.005);
            imu.accel(at(i),0,G*sy,G*cz);
            if(i<45) assert imu.pose(at(i))==null;
            if(i>=52) {
                long t=at(i)-STEP/2;
                VioImu.Pose p=imu.pose(t);
                assert p!=null && p.ns==t && p.segment==1;
                double expected=(i-51)*.01*rate;
                maxErr=Math.max(maxErr,Math.abs(p.yaw-expected));
                check(p.yaw,expected,1e-9);
                check(p.ax,0,1e-10); check(p.ay,0,1e-10);
                check(p.ground(0,0,90,.6)[1],.6*sy/cz,1e-9);
            }
        }
        System.out.printf(Locale.US,"IMU tilted 100 Hz turn, max interpolated yaw error %.3g rad%n",maxErr);
        assert imu.pose(at(600)).yaw>2*Math.PI;
        assert imu.pose(at(549))==null && imu.pose(at(601))==null;
    }

    private static void preintegration() {
        VioImu imu=new VioImu();
        // 50 Hz accel, 100 Hz gyro, with delivery order deliberately swapped.
        VioImu.Pose a=null;
        for(int i=0;i<=150;i++) {
            if(i%2==0) imu.accel(at(i),i>50?1:0,0,G);
            imu.gyro(at(i),0,0,0);
            if (i==100) a=imu.pose(at(99)+STEP/2);
        }
        VioImu.Pose b=imu.pose(at(139)+STEP/2);
        assert a!=null && b!=null && a.segment==b.segment;
        double dt=(b.ns-a.ns)*1e-9;
        double dp=b.px-a.px-a.vx*dt;
        check(b.vx-a.vx,.4,.001);
        check(dp,.08,.0003);
        check(b.vy,0,1e-9); check(b.py,0,1e-9);
        System.out.printf(Locale.US,"IMU interval %.3f s, target 0.080000 m, propagated %.6f m%n",dt,dp);
        // Δv and Δp are independent of the arbitrary integrated velocity before the interval.
        imu.gyro(at(150),0,0,-3);
        assert imu.pose(at(150)).yaw==0;
        imu.accel(at(151),Double.NaN,0,G);
        assert imu.pose(at(150))==null;
    }

    private static void outages() {
        VioImu imu=new VioImu();
        for(int i=0;i<=60;i++) {
            imu.accel(at(i),0,0,G);
            imu.gyro(at(i),0,0,.5);
        }
        assert imu.pose(at(60))==null;
        for(int i=61;i<=130;i++) {
            imu.accel(at(i),0,0,G);
            imu.gyro(at(i),0,0,0);
        }
        int old=imu.pose(at(130)).segment;
        imu.gyro(at(150),0,0,0);
        assert imu.pose(at(130))==null && imu.pose(at(150))==null;
        for(int i=151;i<=220;i++) {
            imu.accel(at(i),0,0,G);
            imu.gyro(at(i),0,0,0);
        }
        assert imu.pose(at(220)).segment!=old;
        imu.reset();
        for (int i=230;i<360;i++) imu.accel(at(i),0,0,G);
        assert imu.pose(at(359))==null;
    }

    private static void noisyTurn() {
        // Flat-floor rigid mount, 30° tilt, 0.4 m/s and 0.6 rad/s left turn.
        // The reference acceleration includes centripetal force in device -X.
        Random noise=new Random(925);
        VioImu imu=new VioImu();
        double sy=.5,cz=Math.sqrt(.75),rate=.6;
        double sum=0, sumZ=0, groundSum=0, naive=0, prevZ=.006;
        int samples=0;
        for(int i=0;i<=662;i++) {
            double w=i>60?rate:0;
            if (i%2==0) {
                imu.accel(at(i)+4_000_000L,-.4*w+.04*noise.nextGaussian(),
                        G*sy+.04*noise.nextGaussian(),G*cz+.04*noise.nextGaussian());
            }
            double z=w*cz+.006+.003*noise.nextGaussian();
            imu.gyro(at(i),.002+.003*noise.nextGaussian(),w*sy-.004+.003*noise.nextGaussian(),z);
            if(i>60) naive+=.005*(prevZ+z);
            prevZ=z;
            if (i>=66 && i%6==0) {
                long t=at(i)-7_000_000L;
                VioImu.Pose p=imu.pose(t);
                assert p!=null;
                double exact=rate*(i-61.2)*.01;
                sum+=Math.pow(p.yaw-exact,2);
                sumZ+=Math.pow(naive-.007*z-exact,2);
                double[] center=p.ground(0,0,90,.6);
                groundSum+=center[0]*center[0]+Math.pow(center[1]-.6*sy/cz,2);
                samples++;
            }
        }
        double err=Math.sqrt(sum/samples), zErr=Math.sqrt(sumZ/samples);
        double floor=Math.sqrt(groundSum/samples);
        assert samples==100 && err<.012 && err<.10*zErr && floor<.01;
        System.out.printf(Locale.US,"IMU noisy tilted turn: raw z / level yaw RMSE %.6f / %.6f rad, ground ray %.6f m (%d samples)%n",
                zErr,err,floor,samples);
    }

    public static void main(String[] args) {
        projection(); turn(); preintegration(); outages(); noisyTurn();
        System.out.println("[PASS] VIO IMU: orientation, floor metric, tilt, bias, interpolation, gaps, segment, gyro-only yaw");
    }
}
