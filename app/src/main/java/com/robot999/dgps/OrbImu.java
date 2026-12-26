package com.robot999.dgps;

import java.util.ArrayList;

/** Synchronize Android device-frame m/s² and rad/s without extrapolating either stream. */
final class OrbImu {
    private static final int LIMIT=2048; // about ten seconds per stream at 200 Hz
    private static final long MAX_GAP_NS=50_000_000L;
    private final ArrayList<Sample> accelerometer=new ArrayList<>(), gyroscope=new ArrayList<>();
    private long accepted;

    private static final class Sample {
        final long ns;
        final double x,y,z;
        Sample(long ns,double x,double y,double z) {
            this.ns=ns; this.x=x; this.y=y; this.z=z;
        }
    }

    synchronized void accel(long ns,double x,double y,double z) {
        append(accelerometer,ns,x,y,z);
    }

    synchronized void gyro(long ns,double x,double y,double z) {
        append(gyroscope,ns,x,y,z);
    }

    private static void append(ArrayList<Sample> data,long ns,double x,double y,double z) {
        if(ns<=0 || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) return;
        if(!data.isEmpty()) {
            long dt=ns-data.get(data.size()-1).ns;
            if(dt<=0) return;
            if(dt>MAX_GAP_NS) data.clear();
        }
        if(data.size()==LIMIT) data.remove(0);
        data.add(new Sample(ns,x,y,z));
    }

    // Index of the last sample at or before t. The caller checks coverage first.
    private static int floor(ArrayList<Sample> data,long t) {
        int low=0,high=data.size();
        while(high-low>1) {
            int mid=(low+high)/2;
            if(data.get(mid).ns<=t) low=mid;
            else high=mid;
        }
        return low;
    }

    private static void interpolate(ArrayList<Sample> data,long t,double[] out,int pos) {
        int i=floor(data,t);
        Sample a=data.get(i);
        Sample b=a.ns==t?a:data.get(i+1);
        double u=a==b?0:(double)(t-a.ns)/(b.ns-a.ns);
        out[pos]=a.x+u*(b.x-a.x);
        out[pos+1]=a.y+u*(b.y-a.y);
        out[pos+2]=a.z+u*(b.z-a.z);
    }

    /**
     * Return rows [seconds, ax, ay, az, gx, gy, gz] through the exposure midpoint.
     * ORB-SLAM3 keeps the last IMU point as the start of the next interval. Emit
     * that endpoint exactly once, even if it already falls on a gyroscope tick.
     * Null means that the current frame is outside joint sensor coverage.
     */
    synchronized double[] through(long ns) {
        if(ns<=accepted || accelerometer.isEmpty() || gyroscope.isEmpty()) return null;
        long start=Math.max(accelerometer.get(0).ns,gyroscope.get(0).ns);
        if(accepted!=0 && start>accepted)
            throw new IllegalStateException("IMU 数据中断或缓冲区已满，请重启或改用纯视觉");
        if(ns<start || ns>accelerometer.get(accelerometer.size()-1).ns
                || ns>gyroscope.get(gyroscope.size()-1).ns) return null;

        int from=floor(gyroscope,Math.max(start,accepted));
        if(gyroscope.get(from).ns<start || gyroscope.get(from).ns<=accepted) from++;
        int end=floor(gyroscope,ns);
        if(gyroscope.get(end).ns<ns) end++;
        double[] rows=new double[(end-from+1)*7];
        for(int i=from;i<=end;i++) {
            long t=i==end?ns:gyroscope.get(i).ns;
            int pos=(i-from)*7;
            rows[pos]=t*1e-9;
            interpolate(accelerometer,t,rows,pos+1);
            interpolate(gyroscope,t,rows,pos+4);
        }
        return rows;
    }

    // Only advance after the tracking worker has accepted the image. Keep the
    // last raw sample on each side as the interpolation anchor for later frames.
    synchronized void consumed(long ns) {
        accepted=ns;
        accelerometer.subList(0,floor(accelerometer,ns)).clear();
        gyroscope.subList(0,floor(gyroscope,ns)).clear();
    }
}
