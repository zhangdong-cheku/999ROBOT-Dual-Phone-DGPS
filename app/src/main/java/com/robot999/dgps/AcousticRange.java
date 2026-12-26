package com.robot999.dgps;

import android.Manifest;
import android.annotation.SuppressLint;
import android.content.Context;
import android.content.pm.PackageManager;
import android.media.*;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import java.io.IOException;
import java.net.*;
import java.nio.ByteBuffer;
import java.util.Arrays;
import java.util.Locale;
import java.util.concurrent.ThreadLocalRandom;

/** One foreground experiment per Base arming. Only intervals and quality, never audio, leave the phone. */
final class AcousticRange {
    private static final int PORT = 19992, MAGIC = 0x39414331, LENGTH = 40;
    private static final int HELLO = 1, CHALLENGE = 2, START = 3, READY = 4, GO = 5, RESULT = 6;
    private final Context app;
    private final boolean base;
    private final long session;
    private final String baseIp;
    private final RadioSink sink;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private volatile Round round;
    private boolean enabled;

    AcousticRange(Context context, boolean base, long baseSession, String baseIp, RadioSink sink) {
        app = context.getApplicationContext();
        this.base = base;
        session = baseSession;
        this.baseIp = baseIp;
        this.sink = sink;
    }

    void start() {
        if (enabled) return;
        if (session == 0 || (!base && (baseIp == null || baseIp.isEmpty())) ||
                app.checkSelfPermission(Manifest.permission.RECORD_AUDIO) != PackageManager.PERMISSION_GRANTED) {
            sink.status("声学实验需麦克风权限及有效基站");
            return;
        }
        enabled = true;
        if (base) launch();
        else sink.status("声学实验 · 请先启动基站待命，再单次测量");
    }

    void ping() { if (!base && enabled && round == null) launch(); }

    private void launch() {
        round = new Round();
        round.start();
        sink.status(base ? "声学实验 · 单次待命，暂未录音" : "声学实验 · 等待基站回应");
    }

    void stop() {
        enabled = false;
        Round old = round;
        round = null;
        if (old != null) {
            old.interrupt();
            DatagramSocket socket = old.socket;
            if (socket != null) socket.close();
        }
    }

    private final class Round extends Thread {
        private volatile DatagramSocket socket;
        private long request, challenge, stamp;
        private AcousticTof.Estimate estimate;

        Round() { super("dgps-acoustic"); }

        @Override public void run() {
            String message;
            try (DatagramSocket s = new DatagramSocket(base ? PORT : 0)) {
                socket = s;
                check();
                if (base) {
                    // A fresh challenge prevents a replayed request from starting the microphone.
                    s.setSoTimeout(30000);
                    receive(HELLO);
                    s.setSoTimeout(1800);
                    challenge = randomId();
                    send(CHALLENGE, null);
                    receive(START);
                } else {
                    s.connect(InetAddress.getByName(baseIp), PORT);
                    s.setSoTimeout(1800);
                    request = randomId();
                    send(HELLO, null);
                    receive(CHALLENGE);
                }
                AcousticTof.Interval local = capture();
                check();
                if (base) {
                    send(RESULT, local);
                    message = local == null ? "声学信号弱或回声过强" : "已发送声学间隔";
                } else {
                    estimate = AcousticTof.solve(local, receive(RESULT));
                    if (estimate == null || SystemClock.elapsedRealtimeNanos() - stamp > 1_400_000_000L) {
                        estimate = null;
                        message = "声学无解 · 检查距离、噪声、反射或录音延迟";
                    } else message = String.format(Locale.US, "声学实验 · %.2f m ±%.2f m", estimate.meters, estimate.sigma);
                }
            } catch (InterruptedException e) { return; }
            catch (IOException e) { message = "声学实验 · 握手超时或链路中断"; }
            catch (RuntimeException e) { message = "声学实验 · 请检查麦克风、媒体音量及外放设备"; }
            final String status = message;
            ui.post(() -> {
                if (round != this) return;
                round = null;
                if (base) enabled = false;
                sink.status(status + (base ? " · 基站本轮结束" : ""));
                if (enabled && estimate != null)
                    sink.sample(FusionEngine.Source.ACOUSTIC, stamp, estimate.meters, estimate.sigma);
            });
        }

        private long randomId() {
            return ThreadLocalRandom.current().nextLong(1, Long.MAX_VALUE);
        }

        private void check() throws InterruptedException {
            if (round != this || isInterrupted()) throw new InterruptedException();
        }

        private void send(int type, AcousticTof.Interval data) throws IOException {
            byte[] bytes = ByteBuffer.allocate(LENGTH).putInt(MAGIC).putInt(type).putLong(session)
                    .putLong(request).putLong(challenge).putInt(data == null ? 0 : data.samples)
                    .putFloat(data == null ? 0 : (float) data.quality).array();
            socket.send(new DatagramPacket(bytes, bytes.length, socket.getRemoteSocketAddress()));
        }

        private AcousticTof.Interval receive(int expected) throws IOException, InterruptedException {
            byte[] bytes = new byte[LENGTH + 1];
            long deadline = SystemClock.elapsedRealtime() + socket.getSoTimeout();
            while (true) {
                check();
                long remaining = deadline - SystemClock.elapsedRealtime();
                if (remaining <= 0) throw new SocketTimeoutException();
                socket.setSoTimeout((int) remaining);
                DatagramPacket p = new DatagramPacket(bytes, bytes.length);
                socket.receive(p);
                if (p.getLength() != LENGTH) continue;
                ByteBuffer b = ByteBuffer.wrap(bytes);
                if (b.getInt() != MAGIC || b.getInt() != expected || b.getLong() != session) continue;
                long id = b.getLong(), proof = b.getLong();
                if (expected == HELLO) {
                    if (id <= 0 || proof != 0) continue;
                    request = id;
                    socket.connect(p.getSocketAddress());
                } else {
                    if (request != id || proof <= 0) continue;
                    if (expected == CHALLENGE) challenge = proof;
                    else if (challenge != proof) continue;
                }
                socket.setSoTimeout(1800);
                return new AcousticTof.Interval(b.getInt(), b.getFloat());
            }
        }

        private void waitUntil(long deadline) throws InterruptedException {
            long delay = deadline - SystemClock.elapsedRealtime();
            if (delay > 0) Thread.sleep(delay);
            check();
        }

        @SuppressLint("MissingPermission")
        private AcousticTof.Interval capture() throws IOException, InterruptedException {
            check();
            AudioManager manager = app.getSystemService(AudioManager.class);
            if (manager == null || manager.getMode() != AudioManager.MODE_NORMAL ||
                    manager.getStreamVolume(AudioManager.STREAM_MUSIC) == 0) throw new IllegalStateException();
            int rate = AcousticTof.RATE;
            AudioRecord mic = null;
            AudioTrack speaker = null;
            short[] samples = new short[rate * 2];
            int count = 0;
            try {
                int source = "true".equals(manager.getProperty(AudioManager.PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED))
                        ? MediaRecorder.AudioSource.UNPROCESSED : MediaRecorder.AudioSource.VOICE_RECOGNITION;
                mic = new AudioRecord(source, rate, AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT,
                        samples.length * 2);
                if (mic.getState() != AudioRecord.STATE_INITIALIZED || mic.getSampleRate() != rate ||
                        mic.getBufferSizeInFrames() < rate) throw new IllegalStateException();
                short[] tone = new short[rate / 7];
                System.arraycopy(AcousticTof.chirp(!base), 0, tone, rate / 16, AcousticTof.LENGTH);
                speaker = new AudioTrack.Builder().setAudioAttributes(new AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_MEDIA).setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION).build())
                        .setAudioFormat(new AudioFormat.Builder().setSampleRate(rate)
                        .setChannelMask(AudioFormat.CHANNEL_OUT_MONO).setEncoding(AudioFormat.ENCODING_PCM_16BIT).build())
                        .setTransferMode(AudioTrack.MODE_STATIC).setBufferSizeInBytes(tone.length * 2).build();
                if (speaker.write(tone, 0, tone.length) != tone.length ||
                        speaker.setVolume(.65f) != AudioTrack.SUCCESS) throw new IllegalStateException();
                if (!base) { send(START, null); receive(READY); }
                check();
                mic.startRecording();
                if (mic.getRecordingState() != AudioRecord.RECORDSTATE_RECORDING) throw new IllegalStateException();
                long recordingStart = SystemClock.elapsedRealtime();
                if (base) {
                    send(READY, null);
                    socket.setSoTimeout(550);
                    receive(GO);
                } else send(GO, null);
                long t = SystemClock.elapsedRealtime();
                stamp = SystemClock.elapsedRealtimeNanos() + 325_000_000L;
                ui.post(() -> { if (round == this) sink.status("声学实验 · 正在收发两个短音，请静止"); });
                waitUntil(t + 65);
                AudioTimestamp first = new AudioTimestamp(), last = new AudioTimestamp();
                boolean haveClock = mic.getTimestamp(first, AudioTimestamp.TIMEBASE_MONOTONIC) == AudioRecord.SUCCESS
                        && first.framePosition > 0 && first.nanoTime > 0;
                waitUntil(t + (base ? 390 : 70));
                speaker.play();
                // Check during the silent lead-in. Do not change the system route or volume.
                Thread.sleep(25);
                AudioDeviceInfo out = speaker.getRoutedDevice(), in = mic.getRoutedDevice();
                if (out == null || out.getType() != AudioDeviceInfo.TYPE_BUILTIN_SPEAKER ||
                        in == null || in.getType() != AudioDeviceInfo.TYPE_BUILTIN_MIC) throw new IllegalStateException();
                waitUntil(t + 670);
                if (SystemClock.elapsedRealtime() - recordingStart > 1450) return null;
                if (haveClock && mic.getTimestamp(last, AudioTimestamp.TIMEBASE_MONOTONIC) == AudioRecord.SUCCESS &&
                        !AcousticTof.continuousClock(last.framePosition - first.framePosition,
                                last.nanoTime - first.nanoTime)) return null;
                // No read or thread scheduling gap between the two detections. The recorder
                // buffer holds the entire experiment; discard incomplete or overrun buffers.
                while (count < samples.length) {
                    int n = mic.read(samples, count, samples.length - count, AudioRecord.READ_NON_BLOCKING);
                    if (n < 0) throw new IllegalStateException();
                    if (n == 0) break;
                    count += n;
                }
                if (count < rate / 2 || count >= samples.length) return null;
            } finally {
                if (mic != null) mic.release();
                if (speaker != null) speaker.release();
            }
            check();
            try { return AcousticTof.interval(samples, count); }
            finally { Arrays.fill(samples, (short) 0); }
        }
    }
}
