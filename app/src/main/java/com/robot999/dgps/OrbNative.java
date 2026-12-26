package com.robot999.dgps;

/** Loaded only by the single-session :orb3 service, never by the UI or GNSS process. */
final class OrbNative {
    static { System.loadLibrary("orb999"); }
    static native void start(String vocabulary,String settings,boolean inertial);
    static native double[] track(byte[] gray,int width,int height,long ns,double[] imu);
    static native void stop();
    private OrbNative() {}
}
