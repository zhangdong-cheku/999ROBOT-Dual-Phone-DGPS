package com.robot999.dgps;

import java.io.StringReader;
import java.util.Locale;
import java.util.Properties;

public final class OrbSettingsTest {
    private static Properties measured(boolean imu) throws Exception {
        Properties p=new Properties();
        p.load(new StringReader("width=640\nheight=480\norientation=90\nfx=509\nfy=510.5\ncx=319\ncy=239.5\n"
                +"k1=-0.017\nk2=0.01\nk3=0\np1=-0.000012\np2=0.000032\n"
                +(imu?"T_b_c1=0,-1,0,0.032,-1,0,0,0.041,0,0,-1,-0.005,0,0,0,1\n"
                +"NoiseGyro=1.12e-3\nNoiseAcc=0.021\nGyroWalk=5.9e-5\nAccWalk=0.0025\nFrequency=195\n":"")));
        return p;
    }
    private static String make(Properties p,boolean imu) {
        return OrbSettings.yaml(640,480,530,531,320,240,90,imu,p);
    }
    private static void reject(Runnable check) {
        try { check.run(); }
        catch(IllegalArgumentException expected) {
            assert expected.getMessage()!=null && !expected.getMessage().isEmpty();
            return;
        }
        throw new AssertionError("accepted invalid calibration");
    }
    private static void invalid(String key,String value) throws Exception {
        Properties p=measured(true);
        p.setProperty(key,value);
        reject(()->make(p,true));
    }
    private static void orientations() {
        String[] firstRows={"1.0, 0.0, 0.0, 0.0, 0.0, -1.0",
                "0.0, -1.0, 0.0, 0.0, -1.0, 0.0",
                "-1.0, 0.0, 0.0, 0.0, 0.0, 1.0",
                "0.0, 1.0, 0.0, 0.0, 1.0, 0.0"};
        for(int i=0;i<4;i++) {
            String s=OrbSettings.yaml(640,480,530,531,320,240,90*i,true,new Properties());
            assert s.contains("data: ["+firstRows[i]+", 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0]");
            assert s.contains("IMU.Frequency: 200.0\n");
        }
        reject(()->OrbSettings.yaml(640,480,530,531,320,240,45,true,new Properties()));
        reject(()->OrbSettings.yaml(640,480,Double.NaN,531,320,240,90,false,new Properties()));
        reject(()->OrbSettings.yaml(160,120,130,130,80,60,90,true,new Properties()));
    }
    private static void modes() throws Exception {
        String mono=make(new Properties(),false);
        assert mono.startsWith("%YAML:1.0\nFile.version: \"1.0\"\nCamera.type: \"PinHole\"\n");
        assert mono.contains("Camera1.fx: 530.0\n") && mono.contains("Camera.width: 640\n");
        assert mono.contains("Camera.fps: 30\n") && mono.contains("Viewer.ViewpointF: 500.0\n");
        assert !mono.contains("IMU.");
        Properties camera=measured(false),full=measured(true);
        String visual=make(camera,false);
        assert visual.equals(make(full,false));
        assert visual.contains("Camera1.fx: 509.0\n") && visual.contains("Camera1.k1: -0.017\n");
        assert !visual.contains("IMU.");
        reject(()->make(camera,true));
        Properties copy=(Properties)full.clone();
        String imu=make(full,true);
        assert copy.equals(full);
        assert imu.equals(OrbSettings.yaml(640,480,Double.NaN,Double.NaN,Double.NaN,Double.NaN,90,true,full));
        assert imu.contains("IMU.Frequency: 195.0\n") && imu.contains("IMU.NoiseAcc: 0.021\n");
        assert imu.contains("IMU.T_b_c1: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: f\n");
        assert imu.contains("data: [0.0, -1.0, 0.0, 0.032, -1.0, 0.0, 0.0, 0.041, 0.0, 0.0, -1.0, -0.005,");
        for(String key:full.stringPropertyNames()) {
            Properties cut=(Properties)full.clone();
            cut.remove(key);
            reject(()->make(cut,true));
        }
    }
    public static void main(String[] args) throws Exception {
        Locale before=Locale.getDefault();
        try {
            Locale.setDefault(Locale.FRANCE);
            orientations();
            modes();
            invalid("width","480"); invalid("height","720"); invalid("orientation","270");
            invalid("fx","NaN"); invalid("fy","Infinity"); invalid("fx","-1"); invalid("cy","480");
            invalid("fx","500\nSystem.LoadAtlasFromFile: bad"); invalid("fps","60");
            invalid("k1","0"); invalid("k3","NaN"); invalid("p2","2");
            invalid("Frequency","19"); invalid("NoiseGyro","0"); invalid("GyroWalk","-0.1");
            invalid("T_b_c1","0,-1,0,0");
            invalid("T_b_c1","0,-1,0,NaN,-1,0,0,0,0,0,-1,0,0,0,0,1");
            invalid("T_b_c1","0,-1,0,32,-1,0,0,0,0,0,-1,0,0,0,0,1");
            invalid("T_b_c1","0,-1,0,0,-1,0,0,0,0,0,-1,0,0,0,1,0");
            invalid("T_b_c1","0,-1,0,0,-1,0,0,0,0,0,1,0,0,0,0,1");
            invalid("T_b_c1","0,-1,0,0,-1,0.09,0,0,0,0,-1,0,0,0,0,1");
            invalid("T_b_c1","0,1,0,0,1,0,0,0,0,0,-1,0,0,0,0,1");
        } finally { Locale.setDefault(before); }
        System.out.println("ORB settings: mono, IMU, 4 orientations, calibration and rejection checks passed");
    }
}
