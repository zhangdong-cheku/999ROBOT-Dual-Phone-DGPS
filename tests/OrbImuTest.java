package com.robot999.dgps;

/** Desktop replay of asynchronous Camera2, gyroscope and accelerometer timestamps. */
public final class OrbImuTest {
    private static final long START=1_234_567_890_123_456L;
    private static long t(int ms) { return START+ms*1_000_000L; }
    private static void accel(OrbImu imu,int ms) {
        imu.accel(t(ms),.002*ms,-.003*ms,9.80665+.001*ms);
    }
    private static void gyro(OrbImu imu,int ms) {
        imu.gyro(t(ms),-.007*ms,.004*ms,.009*ms);
    }
    private static void near(double a,double b) {
        assert Math.abs(a-b)<1e-9 : a+" vs "+b;
    }
    private static void row(double[] rows,int i,double ms) {
        int j=7*i;
        near(rows[j],(START+Math.round(ms*1_000_000))*1e-9);
        near(rows[j+1],.002*ms); near(rows[j+2],-.003*ms); near(rows[j+3],9.80665+.001*ms);
        near(rows[j+4],-.007*ms); near(rows[j+5],.004*ms); near(rows[j+6],.009*ms);
    }
    private static void asyncReplay() {
        OrbImu imu=new OrbImu();
        assert imu.through(t(1))==null;
        for(int i=0;i<=20;i+=5) gyro(imu,i);
        for(int i=2;i<=32;i+=10) accel(imu,i);
        assert imu.through(t(1))==null;  // no accelerometer yet
        assert imu.through(t(21))==null; // gyro has not caught up
        double[] first=imu.through(t(20));
        assert first.length==4*7;
        for(int i=0;i<4;i++) row(first,i,5*(i+1));
        imu.consumed(t(20));
        assert imu.through(t(20))==null;
        for(int i=25;i<=40;i+=5) gyro(imu,i);
        imu.gyro(t(40),0,0,0); // duplicate
        imu.gyro(t(39),0,0,0); // stale
        imu.accel(t(35),Double.NaN,1,1);
        imu.accel(t(36),1,1,Double.POSITIVE_INFINITY);
        assert imu.through(t(33))==null;
        double[] skipped=imu.through(t(27)+500_000);
        assert skipped.length==2*7;
        row(skipped,0,25); row(skipped,1,27.5);
        // Tracking worker busy. Do not commit this frame or its synthetic endpoint.
        accel(imu,42);
        double[] next=imu.through(t(38)+500_000);
        assert next.length==4*7;
        row(next,0,25); row(next,1,30); row(next,2,35); row(next,3,38.5);
        imu.consumed(t(38)+500_000);
        double[] exact=imu.through(t(40));
        assert exact.length==7;
        row(exact,0,40);
        imu.consumed(t(40));
        gyro(imu,45);
        row(imu.through(t(42)),0,42);
    }
    private static void interruption(boolean overflow) {
        OrbImu imu=new OrbImu();
        for(int i=0;i<=30;i+=5) { gyro(imu,i); accel(imu,i); }
        assert imu.through(t(30))!=null;
        imu.consumed(t(30));
        int end=overflow?15_000:100;
        for(int i=35;i<=end;i+=5) {
            gyro(imu,i);
            if(overflow || i>=95) accel(imu,i);
        }
        try {
            imu.through(t(end));
            throw new AssertionError("silently integrated across missing samples");
        } catch(IllegalStateException expected) {
            assert expected.getMessage().contains("IMU");
        }
    }
    private static void continuousReplay() {
        OrbImu imu=new OrbImu();
        long last=0;
        int ticks=0,frames=0;
        for(int ms=0;ms<=30_000;ms++) {
            if(ms%5==0) gyro(imu,ms);
            if(ms%8==0) accel(imu,ms);
            if(ms<10 || ms%33!=0) continue;
            int exposure=ms-10;
            double[] rows=imu.through(t(exposure));
            assert rows!=null && rows.length>=7;
            if((ms/33)%3==0) continue;
            for(int j=0;j<rows.length;j+=7) {
                long ns=Math.round(rows[j]*1e9);
                assert ns>last && ns<=t(exposure);
                if(ns==t(ticks*5)) ticks++;
                else assert ns==t(exposure);
                last=ns;
            }
            assert last==t(exposure);
            imu.consumed(last);
            frames++;
        }
        assert ticks==(last-START)/5_000_000L+1;
        System.out.println("ORB IMU replay: "+frames+" frames, "+ticks+" gyro samples, no gaps or duplicates");
    }
    public static void main(String[] args) {
        asyncReplay();
        interruption(false);
        interruption(true);
        continuousReplay();
    }
}
