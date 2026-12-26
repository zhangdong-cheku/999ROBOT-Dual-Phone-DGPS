package com.robot999.dgps;

import java.util.Arrays;
import java.util.Properties;

/** Builds a typed OpenCV FileStorage document for ORB-SLAM3's v1 Settings reader. */
final class OrbSettings {
    private OrbSettings() {}

    static String yaml(int w,int h,double fx,double fy,double cx,double cy,int orientation,
                       boolean inertial,Properties calibration) {
        if(w<480 || h<320 || w>1440 || h>1080)
            throw new IllegalArgumentException("后摄分辨率超出支持范围");
        if(orientation<0 || orientation>270 || orientation%90!=0)
            throw new IllegalArgumentException("后摄传感器方向无效");
        if(calibration==null) throw new IllegalArgumentException("缺少标定配置");

        double k1=0,k2=0,p1=0,p2=0,k3=0;
        double[] tbc=nominal(orientation);
        // Starting estimates only. A file replaces the entire relevant group.
        double ng=.001,na=.02,gw=.0001,aw=.002,hz=200;
        if(!calibration.isEmpty()) {
            Properties p=new Properties();
            p.putAll(calibration);
            if(number(p,"width")!=w || number(p,"height")!=h || number(p,"orientation")!=orientation)
                throw new IllegalArgumentException("标定与后摄不符，当前 "+w+"×"+h+"，方向 "+orientation+"°");
            fx=number(p,"fx"); fy=number(p,"fy"); cx=number(p,"cx"); cy=number(p,"cy");
            k1=number(p,"k1"); k2=number(p,"k2"); p1=number(p,"p1"); p2=number(p,"p2"); k3=number(p,"k3");
            if(Math.abs(k1)>5 || Math.abs(k2)>5 || Math.abs(k3)>5 || Math.abs(p1)>.5 || Math.abs(p2)>.5)
                throw new IllegalArgumentException("针孔相机畸变系数超出范围");
            // Upstream Frame::UndistortKeyPoints skips every coefficient when k1 is zero.
            if((float)k1==0 && (k2!=0 || p1!=0 || p2!=0 || k3!=0))
                throw new IllegalArgumentException("当前引擎不支持 k1 为零而其他畸变系数非零");
            if(inertial || p.containsKey("T_b_c1")) {
                tbc=extrinsic(required(p,"T_b_c1"),tbc);
                ng=number(p,"NoiseGyro"); na=number(p,"NoiseAcc");
                gw=number(p,"GyroWalk"); aw=number(p,"AccWalk"); hz=number(p,"Frequency");
                if(ng<1e-10 || ng>1 || na<1e-10 || na>10 || gw<1e-10 || gw>1 || aw<1e-10 || aw>10)
                    throw new IllegalArgumentException("IMU 噪声或随机游走参数超出范围");
                if(hz<20 || hz>1000) throw new IllegalArgumentException("IMU 采样频率应为 20～1000 Hz");
            }
            if(!p.isEmpty()) throw new IllegalArgumentException("标定文件有未知或不成组的参数");
        }
        if(!(fx>.25*w && fx<5*w && Math.abs(fx-fy)<.1*fx && cx>0 && cx<w && cy>0 && cy<h))
            throw new IllegalArgumentException("后摄焦距或主点无效，请核对标定像素尺寸");

        // Settings.cc requires exact node types, including real-valued IMU.Frequency.
        // String concatenation of doubles preserves the decimal point in all locales.
        String s="%YAML:1.0\nFile.version: \"1.0\"\nCamera.type: \"PinHole\"\n"
                +"Camera.width: "+w+"\nCamera.height: "+h+"\nCamera.fps: 30\nCamera.RGB: 0\n"
                +"Camera1.fx: "+fx+"\nCamera1.fy: "+fy+"\nCamera1.cx: "+cx+"\nCamera1.cy: "+cy+"\n"
                +"Camera1.k1: "+k1+"\nCamera1.k2: "+k2+"\nCamera1.p1: "+p1+"\nCamera1.p2: "+p2+"\nCamera1.k3: "+k3+"\n";
        if(inertial) s+="IMU.T_b_c1: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: f\n   data: "+Arrays.toString(tbc)+"\n"
                +"IMU.NoiseGyro: "+ng+"\nIMU.NoiseAcc: "+na+"\nIMU.GyroWalk: "+gw+"\nIMU.AccWalk: "+aw+"\n"
                +"IMU.Frequency: "+hz+"\nIMU.InsertKFsWhenLost: 0\n";
        // Viewer parameters are mandatory even for a headless System.
        return s+"ORBextractor.nFeatures: 1000\nORBextractor.scaleFactor: 1.2\nORBextractor.nLevels: 8\n"
                +"ORBextractor.iniThFAST: 20\nORBextractor.minThFAST: 7\n"
                +"Viewer.KeyFrameSize: 0.05\nViewer.KeyFrameLineWidth: 1.0\nViewer.GraphLineWidth: 0.9\n"
                +"Viewer.PointSize: 2.0\nViewer.CameraSize: 0.08\nViewer.CameraLineWidth: 3.0\n"
                +"Viewer.ViewpointX: 0.0\nViewer.ViewpointY: -0.7\nViewer.ViewpointZ: -3.5\nViewer.ViewpointF: 500.0\n";
    }

    private static String required(Properties p,String name) {
        Object s=p.remove(name);
        if(!(s instanceof String) || ((String)s).trim().isEmpty())
            throw new IllegalArgumentException("标定文件缺少 "+name);
        return ((String)s).trim();
    }
    private static double number(Properties p,String name) {
        return parse(required(p,name),name);
    }
    private static double parse(String value,String name) {
        try {
            double x=Double.parseDouble(value);
            if(Double.isFinite(x)) return x;
        } catch(NumberFormatException ignored) {}
        throw new IllegalArgumentException("标定数值无效 "+name);
    }

    private static double[] nominal(int orientation) {
        // Rotate raw pixels clockwise into the natural display orientation, then
        // convert down to up and the rear optical axis to device -Z.
        int c=orientation==0?1:orientation==180?-1:0;
        int s=orientation==90?1:orientation==270?-1:0;
        return new double[]{c,-s,0,0, -s,-c,0,0, 0,0,-1,0, 0,0,0,1};
    }
    private static double[] extrinsic(String value,double[] expected) {
        String[] fields=value.split(",",-1);
        if(fields.length!=16) throw new IllegalArgumentException("T_b_c1 需要 16 个以逗号分隔的数值");
        double[] t=new double[16];
        for(int i=0;i<16;i++) t[i]=parse(fields[i],"T_b_c1");
        if(t[12]!=0 || t[13]!=0 || t[14]!=0 || t[15]!=1 || t[3]*t[3]+t[7]*t[7]+t[11]*t[11]>.25)
            throw new IllegalArgumentException("T_b_c1 末行或平移无效，平移单位为米");
        double trace=0;
        for(int i=0;i<3;i++) {
            for(int j=0;j<=i;j++) {
                double dot=0;
                for(int k=0;k<3;k++) dot+=t[4*i+k]*t[4*j+k];
                if(Math.abs(dot-(i==j?1:0))>1e-4)
                    throw new IllegalArgumentException("T_b_c1 旋转矩阵不正交");
            }
            for(int k=0;k<3;k++) trace+=t[4*i+k]*expected[4*i+k];
        }
        // trace(R * nominal^T) = 1 + 2 cos(theta). A reflection has trace <= 1.
        if(trace<1+2*Math.cos(Math.toRadians(15)))
            throw new IllegalArgumentException("T_b_c1 与后摄方向不符，请核对手机 IMU 坐标轴和变换方向");
        return t;
    }
}
