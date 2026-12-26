package com.robot999.dgps;

import java.nio.ByteBuffer;
import java.util.Arrays;
import java.util.Locale;
import java.util.Random;
import static com.robot999.dgps.VioFeatures.Point;

/** Synthetic textured floor with known rotation, mild zoom, motion, and exposure change. */
public final class VioFeaturesTest {
    private static final int W=640,H=480,N=1024;
    private static final double MID=(N-1)*.5;
    private static final double[] texture=new double[N*N];

    private static double sample(double[] raster,int width,double x,double y) {
        int p=(int)y*width+(int)x;
        double a=x-(int)x,b=y-(int)y;
        return (1-b)*((1-a)*raster[p]+a*raster[p+1])
                +b*((1-a)*raster[p+width]+a*raster[p+width+1]);
    }
    private static void texture(long seed) {
        Random random=new Random(seed);
        Arrays.fill(texture,128);
        for(int span:new int[]{3,7,13,41}) {
            int dim=2+N/span;
            double[] knots=new double[dim*dim];
            for(int i=0;i<knots.length;i++) knots[i]=random.nextGaussian()*23;
            for(int y=0;y<N;y++) for(int x=0;x<N;x++)
                texture[y*N+x]+=sample(knots,dim,x/(double)span,y/(double)span);
        }
        for(int k=0;k<2000;k++) {
            int x=random.nextInt(N-36), y=random.nextInt(N-36);
            int dx=4+random.nextInt(29),dy=4+random.nextInt(29);
            int off=random.nextInt(160)-80;
            for(int j=y;j<y+dy;j++) for(int i=x;i<x+dx;i++) texture[j*N+i]+=off;
        }
    }
    private static ByteBuffer frame(double angle,double scale,double dx,double dy,
                                    double gain,int pixel,int copies,long seed) {
        Random noise=new Random(seed);
        double s=Math.sin(angle)/scale,c=Math.cos(angle)/scale;
        int stride=W*copies*pixel+17;
        int offset=9;
        ByteBuffer data=ByteBuffer.allocateDirect(offset+stride*H*copies);
        data.position(offset);
        for(int y=0;y<H;y++) for(int x=0;x<W;x++) {
            double u=x-(W-1)*.5-dx,v=y-(H-1)*.5-dy;
            double b=sample(texture,N,MID+c*u+s*v,MID-s*u+c*v);
            byte value=(byte)Math.max(0,Math.min(255,Math.round(gain*b+110*(1-gain)+3*noise.nextGaussian())));
            for(int j=y*copies;j<(y+1)*copies;j++) for(int i=x*copies;i<(x+1)*copies;i++)
                data.put(offset+j*stride+i*pixel,value);
        }
        // Y planes need not contain row padding after the last valid sample.
        data.limit(offset+(H*copies-1)*stride+(W*copies-1)*pixel+1);
        return data.asReadOnlyBuffer();
    }

    private static Point[] points(ByteBuffer buf,int pixel,int copies) {
        int pos=buf.position(),end=buf.limit();
        Point[] p=VioFeatures.detect(buf,W*copies,H*copies,W*copies*pixel+17,pixel);
        assert pos==buf.position() && end==buf.limit();
        assert p.length<=320;
        for(Point q:p) assert q.x>0 && q.x<W*copies && q.y>0 && q.y<H*copies && q.bits.length==4;
        return p;
    }
    private static int[] nearest(Point[] a,Point[] b) {
        int[] pairs=new int[a.length];
        for(int i=0;i<a.length;i++) {
            int best=257,second=257,match=-1;
            for(int j=0;j<b.length;j++) {
                int d=VioFeatures.distance(a[i],b[j]);
                if(d<best) { second=best; best=d; match=j; }
                else if(d<second) second=d;
            }
            pairs[i]=(best<=76 && best<.85*second) ? match : -1;
        }
        return pairs;
    }
    private static void verify(Point[] a,int deg,double scale,double dx,double dy,int minimum) {
        double angle=Math.toRadians(deg),c=Math.cos(angle)*scale,s=Math.sin(angle)*scale;
        Point[] b=points(frame(angle,scale,dx,dy,.83,2,1,393),2,1);
        int[] ab=nearest(a,b),ba=nearest(b,a);
        int total=0,correct=0;
        double error=0;
        for(int i=0;i<a.length;i++) {
            int j=ab[i];
            if(j<0 || ba[j]!=i) continue;
            total++;
            double u=a[i].x-(W-1)*.5,v=a[i].y-(H-1)*.5;
            double x=(W-1)*.5+c*u-s*v+dx,y=(H-1)*.5+s*u+c*v+dy;
            double r=Math.hypot(b[j].x-x,b[j].y-y);
            if(r<=2.5) {correct++; error+=r*r;}
        }
        System.out.printf(Locale.US,"VIO pairs rotation=%d scale=%.3f correct=%d/%d inlier RMSE %.3f px%n",
                deg,scale,correct,total,Math.sqrt(error/correct));
        assert correct>=minimum && correct>=.90*total && error<correct;
    }
    public static void main(String[] args) {
        texture(12591);
        ByteBuffer src=frame(0,1,0,0,1,1,1,55);
        Point[] a=points(src,1,1);
        assert a.length>=200;
        int[] count=new int[12];
        for(Point p:a) count[(int)(p.y*3/H)*4+(int)(p.x*4/W)]++;
        for(int n:count) assert n>=6;
        Point[] doubled=points(frame(0,1,0,0,1,2,2,55),2,2);
        assert doubled.length==a.length;
        for(int i=0;i<a.length;i++) {
            assert VioFeatures.distance(a[i],doubled[i])==0;
            assert Math.abs(2*a[i].x+.5-doubled[i].x)<1e-8;
            assert Math.abs(2*a[i].y+.5-doubled[i].y)<1e-8;
        }
        verify(a,0,1,8.25,-3.5,80);
        verify(a,16,1,12.5,-4.25,50);
        verify(a,48,1.055,-14,11.5,40);
        verify(a,90,1,3,9,60);
        verify(a,165,.94,4,1,35);
        assert VioFeatures.detect(null,W,H,W,1).length==0;
        assert VioFeatures.detect(src,W,H,W-1,1).length==0;
        assert VioFeatures.detect(src,W,H,Integer.MAX_VALUE,2).length==0;
        assert VioFeatures.detect(ByteBuffer.allocate(W*H-1),W,H,W,1).length==0;
        byte[] flat=new byte[W*H];
        Arrays.fill(flat,(byte)130);
        assert VioFeatures.detect(ByteBuffer.wrap(flat),W,H,W,1).length==0;
        Random random=new Random(555);
        for(int i=0;i<flat.length;i++) flat[i]=(byte)(120+random.nextGaussian()*4);
        assert VioFeatures.detect(ByteBuffer.wrap(flat),W,H,W,1).length==0;
        int loops=args.length==0?4:Integer.parseInt(args[0]);
        for(int i=0;i<5;i++) points(src,1,1);
        long[] times=new long[loops];
        for(int i=0;i<loops;i++) {
            long t=System.nanoTime();
            assert points(src,1,1).length==a.length;
            times[i]=System.nanoTime()-t;
        }
        Arrays.sort(times);
        System.out.printf(Locale.US,"[PASS] VIO Y-plane features %d, host median %.2f ms for %d frames, 640x480%n",
                a.length,times[loops/2]*1e-6,loops);
    }
}
