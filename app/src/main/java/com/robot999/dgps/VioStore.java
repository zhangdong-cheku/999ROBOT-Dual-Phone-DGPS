package com.robot999.dgps;

import java.io.*;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.util.zip.CRC32;

/** One calibration profile per local map. Never persist image frames. */
final class VioStore {
    final VioMap map;
    final String lens;
    final double height,fx,fy;
    private static final int MAGIC=0x394d5031;
    VioStore(VioMap map,String lens,double height,double fx,double fy) {
        if(map==null || lens==null || lens.isEmpty() || lens.length()>256 || !(height>=.08 && height<=2.5)
                || !(fx>50 && fx<6000 && fy>50 && fy<6000)) throw new IllegalArgumentException("相机配置无效");
        this.map=map; this.lens=lens; this.height=height; this.fx=fx; this.fy=fy;
    }
    boolean compatible(String id,double h,double fx,double fy) {
        return lens.equals(id) && Math.abs(height-h)<=.001 && Math.abs(this.fx/fx-1)<.025 && Math.abs(this.fy/fy-1)<.025;
    }
    private byte[] profile() throws IOException {
        ByteArrayOutputStream b=new ByteArrayOutputStream();
        DataOutputStream out=new DataOutputStream(b);
        out.writeInt(MAGIC); out.writeUTF(lens); out.writeDouble(height); out.writeDouble(fx); out.writeDouble(fy);
        return b.toByteArray();
    }
    private int check() throws IOException {
        CRC32 crc=new CRC32(); crc.update(profile()); return (int)crc.getValue();
    }
    static VioStore open(File file) throws IOException {
        if(file.length()>4L*1024*1024) throw new IOException("地图过大");
        try(DataInputStream in=new DataInputStream(new BufferedInputStream(new FileInputStream(file)))) {
            if(in.readInt()!=MAGIC) throw new IOException("地图版本错误");
            String lens=in.readUTF();
            double h=in.readDouble(),x=in.readDouble(),y=in.readDouble();
            int expected=in.readInt();
            VioStore store=new VioStore(VioMap.read(in),lens,h,x,y);
            if(store.map.size()==0 || expected!=store.check() || in.read()!=-1) throw new IOException("地图校验失败");
            return store;
        } catch(IllegalArgumentException ex) { throw new IOException("地图配置损坏",ex); }
    }
    void save(File file) throws IOException {
        if(map.size()==0) return;
        File tmp=File.createTempFile("vio-",".partial",file.getParentFile());
        try {
            try(FileOutputStream f=new FileOutputStream(tmp);
                DataOutputStream out=new DataOutputStream(new BufferedOutputStream(f))) {
                out.write(profile()); out.writeInt(check()); map.write(out); out.flush(); f.getFD().sync();
            }
            Files.move(tmp.toPath(),file.toPath(),StandardCopyOption.ATOMIC_MOVE,StandardCopyOption.REPLACE_EXISTING);
        } finally { Files.deleteIfExists(tmp.toPath()); }
    }
}
