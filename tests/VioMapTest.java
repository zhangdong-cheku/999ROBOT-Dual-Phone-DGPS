package com.robot999.dgps;

import java.io.*;
import java.nio.ByteBuffer;
import java.util.*;
import java.util.zip.CRC32;
import static com.robot999.dgps.VioMap.*;

/** Host-side geometry only. The independent camera/IMU tests cover the sensor front end. */
public final class VioMapTest {
    private static final Random rng=new Random(12106);

    private static Feature[] random(int n) {
        Feature[] f=new Feature[n];
        for (int i=0;i<n;i++) {
            long[] bits={rng.nextLong(),rng.nextLong(),rng.nextLong(),rng.nextLong()};
            f[i]=new Feature(rng.nextDouble()-.5,.8*rng.nextDouble()-.4,bits);
        }
        return f;
    }

    private static double wrap(double a) { return Math.atan2(Math.sin(a),Math.cos(a)); }

    /** Generate known poses independently of the solver. 32 distinct bit errors per descriptor. */
    private static Feature[] see(Frame ref,double x,double y,double yaw,int n,double noise) {
        Feature[] current=random(ref.points.length);
        double c=Math.cos(ref.yaw),s=Math.sin(ref.yaw),cx=Math.cos(yaw),sx=Math.sin(yaw);
        for (int i=0;i<n;i++) {
            Feature p=ref.points[i];
            double dx=ref.x+c*p.x-s*p.y-x,dy=ref.y+s*p.x+c*p.y-y;
            long[] bits=p.bits.clone();
            for (int j=0;j<4;j++) {
                long mask=0;
                while (Long.bitCount(mask)<8) mask|=(1L<<rng.nextInt(64));
                bits[j]^=mask;
            }
            current[i]=new Feature(cx*dx+sx*dy+rng.nextGaussian()*noise,
                    cx*dy-sx*dx+rng.nextGaussian()*noise,bits);
        }
        return current;
    }

    private static void trajectory() {
        Frame ref=new Frame(3.1,-2.4,1.1,random(160));
        double drift=0,angle=0;
        int hits=0;
        for (int i=0;i<160;i++) {
            double x=3.1+.1*Math.sin(i*.11),y=-2.4+.18*Math.cos(i*.13);
            double yaw=-Math.PI+2*Math.PI*i/160;
            Feature[] current=see(ref,x,y,yaw,120,.004);
            // Wrong point geometry despite an apparently good descriptor.
            for (int j=0;j<36;j++) current[j]=new Feature(current[j].x+.5,current[j].y-.37,current[j].bits);
            Collections.shuffle(Arrays.asList(current),rng);
            Match m=match(ref,current);
            if (m==null) continue;
            assert m.inliers==84 && m.pairs==120 && m.index==-1;
            assert m.rms<.009;
            drift+=(m.x-x)*(m.x-x)+(m.y-y)*(m.y-y);
            angle+=Math.pow(wrap(m.yaw-yaw),2);
            hits++;
        }
        assert hits==160 && drift/hits<4e-6 && angle/hits<4e-5;
        System.out.printf(Locale.US,"VioMap geometry %d/160, 30%% outliers, XY RMSE %.5f m, yaw RMSE %.4f deg%n",
                hits,Math.sqrt(drift/hits),Math.toDegrees(Math.sqrt(angle/hits)));
    }

    private static void reject() {
        Feature[] source=random(72),bad=new Feature[source.length];
        Frame ref=new Frame(0,0,0,source);
        assert match(ref,null)==null && match(ref,new Feature[321])==null && match(null,source)==null;
        assert match(ref,Arrays.copyOf(source,6))==null;
        for (int mode=0;mode<7;mode++) {
            for (int i=0;i<bad.length;i++) {
                Feature p=source[i];
                switch(mode) {
                    case 0: bad[i]=new Feature(1.15*p.x,1.15*p.y,p.bits); break;  // scale
                    case 1: bad[i]=new Feature(-p.x,p.y,p.bits); break; // mirror
                    case 2: bad[i]=new Feature(p.x,p.y,source[i&~1].bits); break; // equal neighbours
                    case 3: bad[i]=new Feature(p.x,p.y+(i%2==0?.2:-.2),p.bits); break; // two motions
                    case 4: bad[i]=new Feature(p.x,0,p.bits); break; // line
                    case 5: bad[i]=new Feature(p.x*.02,p.y*.02,p.bits); break; // cluster
                    default: bad[i]=new Feature(p.x,p.y,new long[4]); break;
                }
            }
            assert match(mode>=4 ? new Frame(0,0,0,bad) : ref,bad)==null : "negative case "+mode;
        }
        Feature[] narrow=random(96);
        for (int i=0;i<narrow.length;i++) {
            Feature p=narrow[i];
            narrow[i]=new Feature(.09*p.x,.09*p.y,p.bits);
        }
        VioMap lowMount=new VioMap();
        lowMount.add(new Frame(0,0,0,narrow));
        Match relock=lowMount.locate(see(lowMount.get(0),.01,-.005,.75,82,.0006));
        assert relock!=null && Math.hypot(relock.x-.01,relock.y+.005)<.001;
        VioMap place=new VioMap();
        place.add(ref);
        assert place.locate(Arrays.copyOf(source,11))==null;
        place.add(new Frame(.01,.02,.01,source));
        assert place.locate(source)!=null;
        place.add(new Frame(0,3,0,source));
        assert place.locate(source)==null;
        assert place.locate(source,2)!=null && place.locate(source,0)==null;
        place.replacePose(2,0,0,.5);
        assert place.locate(source)==null;
        place.replacePose(2,0,0,0);
        assert place.locate(source)!=null;
        VioMap many=new VioMap();
        for (int i=0;i<22;i++) many.add(new Frame(i,0,0,source));
        assert many.locate(source)==null;
    }

    private static void malformed(byte[] bytes, int offset, int value, boolean crc) throws IOException {
        byte[] copy=bytes.clone();
        ByteBuffer b=ByteBuffer.wrap(copy);
        if (offset>=0) b.putShort(offset,(short)value);
        if (crc) {
            CRC32 check=new CRC32();
            check.update(copy,0,copy.length-4);
            b.putInt(copy.length-4,(int)check.getValue());
        }
        try { read(new ByteArrayInputStream(copy)); throw new AssertionError("damaged map accepted"); }
        catch (IOException expected) { /* corrupt data must not be usable */ }
    }

    private static void store() throws IOException {
        VioMap map=new VioMap();
        Frame ref=new Frame(-23,4.77,-3.12,random(140));
        map.add(ref);
        ByteArrayOutputStream bytes=new ByteArrayOutputStream();
        map.write(bytes);
        byte[] record=bytes.toByteArray();
        bytes.write(75);
        ByteArrayInputStream stream=new ByteArrayInputStream(bytes.toByteArray());
        VioMap loaded=read(stream);
        assert stream.read()==75;
        assert loaded.size()==1 && loaded.get(0).points.length==140;
        assert loaded.locate(ref.points).index==0;
        for (int i=0;i<140;i++) assert Arrays.equals(loaded.get(0).points[i].bits,ref.points[i].bits);
        malformed(Arrays.copyOf(record,record.length-1),-1,0,false);
        malformed(record,0,1,true);   // magic
        malformed(record,4,2,true);   // format
        malformed(record,6,MAX_FRAMES+1,true);
        malformed(record,8,0x7ff8,true);  // NaN pose despite valid checksum
        malformed(record,32,MAX_POINTS+1,true);
        malformed(record,34,0x7ff8,true); // NaN point
        malformed(record,50,123,false);  // bit damage
    }

    private static void retrieval() throws IOException {
        VioMap m=new VioMap();
        for (int i=0;i<MAX_FRAMES;i++) {
            m.add(new Frame(.5*i,0,i*.003,random(MAX_POINTS)));
            if (i==20) assert m.locate(m.get(2).points).index==2; // build index, then append
        }
        m.add(new Frame(200,0,0,random(96)));
        assert m.size()==MAX_FRAMES;
        ByteArrayOutputStream bytes=new ByteArrayOutputStream();
        m.write(bytes);
        assert bytes.size()==12+MAX_FRAMES*(26+48*MAX_POINTS);
        VioMap loaded=read(new ByteArrayInputStream(bytes.toByteArray()));
        assert loaded.size()==MAX_FRAMES;
        long[] times=new long[40];
        int hits=0;
        for (int i=0;i<times.length;i++) {
            int idx=i==0 ? MAX_FRAMES-1 : rng.nextInt(MAX_FRAMES);
            Frame ref=loaded.get(idx);
            Feature[] current=see(ref,ref.x+.05,-.04,-.35,56,.005);
            long t=System.nanoTime();
            Match r=loaded.locate(current);
            times[i]=System.nanoTime()-t;
            assert r!=null && r.index==idx && Math.hypot(r.x-ref.x-.05,r.y+.04)<.005;
            assert loaded.locate(current,idx)==null;
            assert loaded.locate(random(MAX_POINTS))==null;
            hits++;
        }
        Frame early=loaded.get(10);
        loaded.replacePose(10,1,2,.57);
        Match adjusted=loaded.locate(early.points);
        assert Math.hypot(adjusted.x-1,adjusted.y-2)<1e-8 && Math.abs(adjusted.yaw-.57)<1e-8;
        loaded.replacePose(10,early.x,early.y,early.yaw);
        Arrays.sort(times);
        System.out.printf(Locale.US,"VioMap %d frames / %d bytes, %d queries recovered, 40 unrelated rejected, host median %.2f ms%n",
                MAX_FRAMES,bytes.size(),hits,times[times.length/2]*1e-6);
    }

    private static Feature[] view(byte[] strip,int offset,boolean rotated) {
        int w=640,h=480;
        byte[] y=new byte[w*h];
        Random noise=new Random(139+offset);
        for(int j=0;j<h;j++) for(int i=0;i<w;i++) {
            int idx=j*w+i, v=strip[(j+8)*7680+i+offset]&255;
            if(rotated) v=(int)Math.round(.82*v+19+noise.nextGaussian()*2);
            y[rotated?y.length-1-idx:idx]=(byte)v;
        }
        VioFeatures.Point[] p=VioFeatures.detect(ByteBuffer.wrap(y),w,h,w,1);
        Feature[] f=new Feature[p.length];
        for(int i=0;i<p.length;i++)
            f[i]=new Feature((p[i].x-319.5)*.001,(239.5-p[i].y)*.001,p[i].bits);
        return f;
    }

    /** No descriptors or camera poses supplied to the query. Orthographic, 1 mm/px test rig. */
    private static void corridor() throws IOException {
        Random source=new Random(873);
        byte[] strip=new byte[7680*496];
        Arrays.fill(strip,(byte)128);
        for(int span:new int[]{3,8,24}) {
            for(int j=0;j<strip.length/7680;j+=span) for(int i=0;i<7680;i+=span) {
                int v=source.nextInt(69)-34;
                for(int y=j;y<Math.min(j+span,496);y++) for(int x=i;x<i+span;x++)
                    strip[y*7680+x]+=v;
            }
        }
        VioMap map=new VioMap();
        for(int i=0;i<20;i++) map.add(new Frame(.32*i,0,0,view(strip,320*i,false)));
        assert map.size()==20;
        ByteArrayOutputStream buffer=new ByteArrayOutputStream();
        map.write(buffer);
        map=read(new ByteArrayInputStream(buffer.toByteArray()));
        double err=0;
        int hits=0;
        for(int i=0;i<20;i++) {
            int position=320*i+71;
            Match m=map.locate(view(strip,position,true));
            if(m==null) continue;
            assert Math.abs(m.x-position*.001)<.005 && Math.abs(m.y)<.005;
            assert Math.abs(wrap(m.yaw-Math.PI))<.01;
            err+=Math.pow(m.x-position*.001,2)+m.y*m.y;
            hits++;
        }
        assert hits==20;
        // Same visual place copied to a spatially incompatible frame must not be chosen.
        map.add(new Frame(32.0,0,0,map.get(1).points));
        assert map.locate(view(strip,391,true))==null;
        assert map.locate(view(strip,7000,true))==null;
        System.out.printf(Locale.US,"VioMap reloaded Y-plane map %d/20 180-degree revisits, XY RMSE %.6f m%n",
                hits,Math.sqrt(err/hits));
    }

    public static void main(String[] args) throws IOException {
        trajectory(); reject(); store(); retrieval(); corridor();
        System.out.println("[PASS] VioMap: SE(2), ambiguity, corruption, capacity, replay, loop windows");
    }
}
