package com.robot999.dgps;

import android.content.Context;
import android.net.*;
import android.net.wifi.WifiManager;
import android.os.*;
import java.net.*;
import java.util.*;

/**
 * Zero-Server Wi-Fi Hotspot / LAN UDP Differential Link (Base <-> Rover, default port 19990).
 *
 * - Base Phone broadcasts compact CRC32-protected binary GnssEpochs (< 1.2 KB/s at 1 Hz)
 *   to LAN broadcast + optional unicast target IP.
 * - Rover Phone receives Base epochs with < 15 ms LAN latency while holding WifiManager.MulticastLock
 *   so Android 10+ Wi-Fi power-saving never drops broadcast packets.
 */
public final class UdpDiffLink {

    public static final int DEFAULT_PORT = 19990;

    public interface RoverPacketListener {
        void onBaseEpochReceived(RawGnssTypes.GnssEpoch baseEpoch, String senderIp, long rxCount, int bytesLen);
    }

    private final Context context;
    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final RoverPacketListener listener;

    private volatile boolean active = false;
    private volatile String unicastTargetIp = "";
    private DatagramSocket socket;
    private Thread rxThread;
    private WifiManager.MulticastLock multicastLock;
    private volatile long txPacketCount = 0;
    private volatile long rxPacketCount = 0;

    public UdpDiffLink(Context context, RoverPacketListener listener) {
        this.context = context.getApplicationContext();
        this.listener = listener;
    }

    public void setUnicastTargetIp(String ip) {
        this.unicastTargetIp = (ip == null) ? "" : ip.trim();
    }

    public long getTxPacketCount() {
        return txPacketCount;
    }

    public long getRxPacketCount() {
        return rxPacketCount;
    }

    public synchronized void start() {
        if (active) return;
        active = true;
        txPacketCount = 0;
        rxPacketCount = 0;

        try {
            WifiManager wm = (WifiManager) context.getSystemService(Context.WIFI_SERVICE);
            if (wm != null) {
                multicastLock = wm.createMulticastLock("999robot_dgps_udp");
                multicastLock.setReferenceCounted(false);
                multicastLock.acquire();
            }
        } catch (Throwable ignored) {}

        rxThread = new Thread(this::receiveLoop, "dgps-udp-rx");
        rxThread.setDaemon(true);
        rxThread.start();
    }

    public synchronized void stop() {
        active = false;
        if (socket != null) {
            try { socket.close(); } catch (Throwable ignored) {}
            socket = null;
        }
        if (multicastLock != null && multicastLock.isHeld()) {
            try { multicastLock.release(); } catch (Throwable ignored) {}
        }
    }

    /** Send a Base Station epoch asynchronously on a lightweight worker thread. */
    public void broadcastBaseEpoch(RawGnssTypes.GnssEpoch epoch) {
        if (!active || epoch == null) return;
        final byte[] payload = DgpsFrameCodec.encodeBinary(epoch);
        new Thread(() -> {
            DatagramSocket s = socket;
            if (s == null || s.isClosed()) return;
            Set<InetAddress> targets = collectBroadcastAddresses();
            String customIp = unicastTargetIp;
            if (!customIp.isEmpty()) {
                try { targets.add(InetAddress.getByName(customIp)); } catch (Throwable ignored) {}
            }
            boolean sentAny = false;
            for (InetAddress addr : targets) {
                try {
                    DatagramPacket pkt = new DatagramPacket(payload, payload.length, addr, DEFAULT_PORT);
                    s.send(pkt);
                    sentAny = true;
                } catch (Throwable ignored) {}
            }
            if (sentAny) txPacketCount++;
        }, "dgps-udp-tx").start();
    }

    private void receiveLoop() {
        try {
            DatagramSocket s = new DatagramSocket(null);
            s.setReuseAddress(true);
            s.setBroadcast(true);
            s.bind(new InetSocketAddress(DEFAULT_PORT));
            socket = s;

            byte[] buf = new byte[4096];
            Set<String> localIps = getLocalIpv4Set();

            while (active && !s.isClosed()) {
                DatagramPacket pkt = new DatagramPacket(buf, buf.length);
                s.receive(pkt);
                String sender = pkt.getAddress() != null ? pkt.getAddress().getHostAddress() : "";
                // Ignore self-echoed broadcast frames when running in Base mode
                if (localIps.contains(sender) && unicastTargetIp.isEmpty()) continue;

                RawGnssTypes.GnssEpoch decoded = DgpsFrameCodec.decodeBinary(pkt.getData(), pkt.getLength());
                if (decoded != null) {
                    long count = ++rxPacketCount;
                    int len = pkt.getLength();
                    mainHandler.post(() -> listener.onBaseEpochReceived(decoded, sender, count, len));
                }
            }
        } catch (Throwable ignored) {
            // Socket closed cleanly on stop()
        }
    }

    public static String getLocalIpv4Summary() {
        List<String> ips = new ArrayList<>();
        try {
            Enumeration<NetworkInterface> nics = NetworkInterface.getNetworkInterfaces();
            while (nics != null && nics.hasMoreElements()) {
                NetworkInterface nic = nics.nextElement();
                if (!nic.isUp() || nic.isLoopback()) continue;
                Enumeration<InetAddress> addrs = nic.getInetAddresses();
                while (addrs.hasMoreElements()) {
                    InetAddress a = addrs.nextElement();
                    if (a instanceof Inet4Address && !a.isLoopbackAddress()) {
                        ips.add(a.getHostAddress());
                    }
                }
            }
        } catch (Throwable ignored) {}
        return ips.isEmpty() ? "未连Wi-Fi/热点" : String.join(" / ", ips);
    }

    private static Set<String> getLocalIpv4Set() {
        Set<String> set = new HashSet<>();
        try {
            Enumeration<NetworkInterface> nics = NetworkInterface.getNetworkInterfaces();
            while (nics != null && nics.hasMoreElements()) {
                NetworkInterface nic = nics.nextElement();
                if (!nic.isUp()) continue;
                Enumeration<InetAddress> addrs = nic.getInetAddresses();
                while (addrs.hasMoreElements()) {
                    InetAddress a = addrs.nextElement();
                    if (a instanceof Inet4Address) set.add(a.getHostAddress());
                }
            }
        } catch (Throwable ignored) {}
        return set;
    }

    private static Set<InetAddress> collectBroadcastAddresses() {
        Set<InetAddress> out = new LinkedHashSet<>();
        try {
            Enumeration<NetworkInterface> nics = NetworkInterface.getNetworkInterfaces();
            while (nics != null && nics.hasMoreElements()) {
                NetworkInterface nic = nics.nextElement();
                if (!nic.isUp() || nic.isLoopback()) continue;
                for (InterfaceAddress ia : nic.getInterfaceAddresses()) {
                    InetAddress bcast = ia.getBroadcast();
                    if (bcast != null) out.add(bcast);
                }
            }
            out.add(InetAddress.getByName("255.255.255.255"));
        } catch (Throwable ignored) {}
        return out;
    }
}
