package com.robot999.dgps;

import java.nio.ByteBuffer;
import java.util.Arrays;
import java.util.Random;

/**
 * Sparse natural landmarks, with image axes matching the unrotated Camera2 Y plane.
 * One fixed, deterministic 256-test pattern per map format. No Image or buffer
 * references escape the calling camera worker thread.
 */
final class VioFeatures {
    private VioFeatures() {}
    private static final int COLS=10, ROWS=8, PER=9, MAX=320;
    private static final int BORDER=19, THRESHOLD=13, R=15;
    private static final Point[] NONE=new Point[0];
    private static final ThreadLocal<Work> WORK=ThreadLocal.withInitial(Work::new);
    private static final int[] DX=new int[512], DY=new int[512];
    private static final int[] HALF=new int[2*R+1];
    static {
        // Uniform disk, separated pairs. Independent of OpenCV's trained ORB pattern.
        Random random=new Random(9992026);
        for(int i=0;i<DX.length;i++) {
            int x,y;
            do {
                x=random.nextInt(29)-14; y=random.nextInt(29)-14;
            } while(x*x+y*y>196 || ((i&1)!=0 && sq(x-DX[i-1])+sq(y-DY[i-1])<25));
            DX[i]=x; DY[i]=y;
        }
        for(int y=-R;y<=R;y++) HALF[y+R]=(int)Math.sqrt(R*R-y*y);
    }
    private static int sq(int x) { return x*x; }

    static final class Point {
        final double x,y;
        final long[] bits;
        Point(double x,double y,long[] bits) {
            if(bits==null || bits.length!=4) throw new IllegalArgumentException("256-bit descriptor required");
            this.x=x; this.y=y; this.bits=bits;
        }
    }
    static int distance(Point a,Point b) {
        long[] u=a.bits,v=b.bits;
        return Long.bitCount(u[0]^v[0])+Long.bitCount(u[1]^v[1])
                +Long.bitCount(u[2]^v[2])+Long.bitCount(u[3]^v[3]);
    }

    static Point[] detect(ByteBuffer y,int w,int h,int rowStride,int pixelStride) {
        if(y==null || w<64 || h<64 || w>8192 || h>8192 || pixelStride<1
                || rowStride<=(long)(w-1)*pixelStride
                || (long)(h-1)*rowStride+(long)(w-1)*pixelStride>=y.remaining()) return NONE;
        int step=(Math.max(w,h)+799)/800;
        int width=w/step,height=h/step;
        if(Math.min(width,height)<2*BORDER+12) return NONE;
        Work work=WORK.get();
        work.read(y.slice(),width,height,rowStride,pixelStride,step);
        work.find();
        return work.describe(step);
    }

    // A worker keeps scratch arrays between frames; the published points own their bits.
    private static final class Work {
        int w,h;
        byte[] luma=new byte[0],score;
        short[] sums,blur;
        final int[] offset=new int[16], index=new int[COLS*ROWS*PER];
        final double[] quality=new double[index.length];

        void read(ByteBuffer src,int width,int height,int stride,int pixel,int step) {
            w=width; h=height;
            int count=w*h;
            if(luma.length<count) {
                luma=new byte[count]; score=new byte[count];
                sums=new short[count]; blur=new short[count];
            }
            for(int y=0;y<h;y++) {
                int row=y*step*stride;
                if(step==1 && pixel==1) {
                    src.position(row); src.get(luma,y*w,w);
                } else {
                    for(int x=0;x<w;x++) {
                        int start=row+x*step*pixel,v=0;
                        if(step==2) {
                            v=(src.get(start)&255)+(src.get(start+pixel)&255)
                                    +(src.get(start+stride)&255)+(src.get(start+stride+pixel)&255);
                        } else {
                            for(int j=0;j<step;j++) for(int i=0;i<step;i++)
                                v+=src.get(start+j*stride+i*pixel)&255;
                        }
                        luma[y*w+x]=(byte)((v+step*step/2)/(step*step));
                    }
                }
            }
            // Small separable binomial prefilter for the detector.
            for(int i=1;i<count-1;i++)
                sums[i]=(short)((luma[i-1]&255)+2*(luma[i]&255)+(luma[i+1]&255));
            for(int i=w+1;i<count-w-1;i++)
                luma[i]=(byte)((sums[i-w]+2*sums[i]+sums[i+w]+8)>>4);
        }

        // Test for nine consecutive bits on the circular ring, including wrapped arcs.
        private static int starts(int mask) {
            int ring=mask|(mask<<16);
            int runs=ring&(ring>>>1);
            runs&=runs>>>2;
            runs&=runs>>>4;
            return runs&(ring>>>8)&65535;
        }
        private int fast(int p) {
            int c=luma[p]&255;
            if((Math.abs((luma[p-3*w]&255)-c)<=THRESHOLD && Math.abs((luma[p+3*w]&255)-c)<=THRESHOLD)
                    || (Math.abs((luma[p-3]&255)-c)<=THRESHOLD && Math.abs((luma[p+3]&255)-c)<=THRESHOLD)) return 0;
            int hi=0,lo=0;
            for(int k=0;k<16;k++) {
                int d=(luma[p+offset[k]]&255)-c;
                // Store the two threshold tests as sign bits without branches.
                hi|=((THRESHOLD-d)>>>31)<<k;
                lo|=((THRESHOLD+d)>>>31)<<k;
            }
            int arcs=starts(hi)|starts(lo), strongest=0;
            while(arcs!=0) {
                int start=Integer.numberOfTrailingZeros(arcs);
                int limit=255;
                for(int k=start;k<start+9;k++)
                    limit=Math.min(limit,Math.abs((luma[p+offset[k&15]]&255)-c));
                strongest=Math.max(strongest,limit);
                arcs&=arcs-1;
            }
            return strongest;
        }

        // Reject edges with very little gradient energy in the weaker direction.
        private double corner(int p) {
            int xx=0,xy=0,yy=0;
            for(int v=-2;v<=2;v++) for(int u=-2;u<=2;u++) {
                int j=p+v*w+u;
                int x=(luma[j+1]&255)-(luma[j-1]&255);
                int y=(luma[j+w]&255)-(luma[j-w]&255);
                xx+=x*x; xy+=x*y; yy+=y*y;
            }
            double trace=xx+yy;
            double low=.5*(trace-Math.sqrt((double)(xx-yy)*(xx-yy)+4.0*xy*xy));
            return low>1200 && low>trace*.035 ? low : 0;
        }
        void find() {
            int[] ring={-3*w,-3*w+1,-2*w+2,-w+3,3,w+3,2*w+2,3*w+1,
                    3*w,3*w-1,2*w-2,w-3,-3,-w-3,-2*w-2,-3*w-1};
            System.arraycopy(ring,0,offset,0,16);
            Arrays.fill(quality,0);
            for(int y=BORDER-1;y<=h-BORDER;y++) for(int x=BORDER-1;x<=w-BORDER;x++) {
                int i=y*w+x;
                score[i]=(byte)fast(i);
            }
            for(int y=BORDER;y<h-BORDER;y++) for(int x=BORDER;x<w-BORDER;x++) {
                int i=y*w+x,s=score[i]&255;
                if(s==0 || s<=(score[i-1]&255) || s<=(score[i-w-1]&255)
                        || s<=(score[i-w]&255) || s<=(score[i-w+1]&255)
                        || s<(score[i+1]&255) || s<(score[i+w-1]&255)
                        || s<(score[i+w]&255) || s<(score[i+w+1]&255)) continue;
                double q=corner(i);
                int first=PER*((y-BORDER)*ROWS/(h-2*BORDER)*COLS+(x-BORDER)*COLS/(w-2*BORDER));
                int k=first+PER-1;
                if(q<=quality[k]) continue;
                while(k>first && quality[k-1]<q) {
                    quality[k]=quality[k-1]; index[k]=index[k-1]; k--;
                }
                quality[k]=q; index[k]=i;
            }
        }

        // 5x5 intensity sums followed by bilinear sampling at rotated subpixel offsets.
        private void smooth() {
            for(int i=2;i<w*h-2;i++)
                sums[i]=(short)((luma[i-2]&255)+(luma[i-1]&255)+(luma[i]&255)+(luma[i+1]&255)+(luma[i+2]&255));
            for(int i=2*w+2;i<w*h-2*w-2;i++)
                blur[i]=(short)(sums[i-2*w]+sums[i-w]+sums[i]+sums[i+w]+sums[i+2*w]);
        }
        private double sample(double x,double y) {
            int u=(int)x,v=(int)y,p=v*w+u;
            double dx=x-u,dy=y-v;
            return (1-dy)*(blur[p]+dx*(blur[p+1]-blur[p]))
                    +dy*(blur[p+w]+dx*(blur[p+w+1]-blur[p+w]));
        }
        private Point extract(int p,double x,double y,int step) {
            // Intensity moments with a tapered circular window.
            double mx=0,my=0;
            for(int v=-R;v<=R;v++) {
                int half=HALF[v+R],base=p+v*w;
                for(int u=-half;u<=half;u++) {
                    int v0=(luma[base+u]&255)*(R*R-u*u-v*v);
                    mx+=u*v0; my+=v*v0;
                }
            }
            double angle=Math.atan2(my,mx), c=Math.cos(angle),s=Math.sin(angle);
            long[] bits=new long[4];
            double contrast=0;
            for(int k=0;k<512;k+=2) {
                double a=sample(x+c*DX[k]-s*DY[k],y+s*DX[k]+c*DY[k]);
                double b=sample(x+c*DX[k+1]-s*DY[k+1],y+s*DX[k+1]+c*DY[k+1]);
                if(a<b) bits[k>>7]|=1L<<((k>>1)&63);
                contrast+=Math.abs(a-b);
            }
            if(contrast<256*25*5) return null;
            return new Point((x+.5)*step-.5,(y+.5)*step-.5,bits);
        }
        Point[] describe(int step) {
            Point[] points=new Point[MAX];
            boolean smoothed=false;
            int n=0;
            for(int rank=0;rank<PER && n<MAX;rank++) {
                for(int cell=0;cell<COLS*ROWS && n<MAX;cell++) {
                    int key=cell*PER+rank;
                    if(quality[key]<=0) continue;
                    int p=index[key],mass=0,ax=0,ay=0;
                    for(int y=-1;y<=1;y++) for(int x=-1;x<=1;x++) {
                        int a=score[p+y*w+x]&255;
                        mass+=a; ax+=a*x; ay+=a*y;
                    }
                    double u=p%w+(double)ax/mass,v=p/w+(double)ay/mass;
                    double px=(u+.5)*step-.5,py=(v+.5)*step-.5;
                    boolean near=false;
                    for(int i=0;i<n;i++) {
                        double dx=points[i].x-px,dy=points[i].y-py;
                        if(dx*dx+dy*dy<sq(7*step)) { near=true; break; }
                    }
                    if(near) continue;
                    if(!smoothed) { smooth(); smoothed=true; }
                    Point point=extract(p,u,v,step);
                    if(point!=null) points[n++]=point;
                }
            }
            return n==0 ? NONE : n==MAX ? points : Arrays.copyOf(points,n);
        }
    }
}
