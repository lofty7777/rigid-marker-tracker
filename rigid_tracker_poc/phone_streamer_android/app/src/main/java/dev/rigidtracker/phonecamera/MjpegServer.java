package dev.rigidtracker.phonecamera;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.Collections;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

/** Minimal HTTP/1.1 multipart MJPEG server, compatible with OpenCV FFmpeg capture. */
final class MjpegServer {
    interface Listener {
        void onListening(int port);
        void onError(String message);
    }

    private static final byte[] BOUNDARY = "--rigidframe\r\n".getBytes(StandardCharsets.US_ASCII);
    private static final byte[] JPEG_HEADER_PREFIX = "Content-Type: image/jpeg\r\nContent-Length: "
            .getBytes(StandardCharsets.US_ASCII);
    private static final byte[] CRLF = "\r\n".getBytes(StandardCharsets.US_ASCII);

    private final FrameHub hub;
    private final Listener listener;
    private final String deviceId;
    private final String manufacturer;
    private final String model;
    private final String device;
    private final String appVersion;
    private final Set<Socket> clients = Collections.newSetFromMap(new ConcurrentHashMap<>());
    private volatile boolean running = true;
    private volatile ServerSocket serverSocket;
    private volatile int port = -1;

    MjpegServer(FrameHub hub, Listener listener, String deviceId, String manufacturer,
                String model, String device, String appVersion) {
        this.hub = hub;
        this.listener = listener;
        this.deviceId = deviceId;
        this.manufacturer = manufacturer;
        this.model = model;
        this.device = device;
        this.appVersion = appVersion;
    }

    void start() {
        Thread thread = new Thread(this::acceptLoop, "mjpeg-server");
        thread.setDaemon(true);
        thread.start();
    }

    int getPort() {
        return port;
    }

    private void acceptLoop() {
        try {
            ServerSocket candidate = null;
            for (int wanted = 8080; wanted <= 8090 && candidate == null; wanted++) {
                ServerSocket attempt = new ServerSocket();
                attempt.setReuseAddress(true);
                try {
                    attempt.bind(new InetSocketAddress("0.0.0.0", wanted));
                    candidate = attempt;
                } catch (IOException busy) {
                    try { attempt.close(); } catch (IOException ignored) { }
                }
            }
            if (candidate == null) throw new IOException("No free port in 8080..8090");
            serverSocket = candidate;
            port = candidate.getLocalPort();
            listener.onListening(port);
            while (running) {
                Socket client = candidate.accept();
                clients.add(client);
                Thread worker = new Thread(() -> serve(client), "mjpeg-client");
                worker.setDaemon(true);
                worker.start();
            }
        } catch (IOException error) {
            if (running) listener.onError(error.getMessage() == null ? error.toString() : error.getMessage());
        }
    }

    private void serve(Socket socket) {
        try {
            socket.setTcpNoDelay(true);
            String path = readRequestPath(socket);
            OutputStream out = socket.getOutputStream();
            if ("/info".equals(path) || "/".equals(path)) {
                byte[] body = infoJson().getBytes(StandardCharsets.UTF_8);
                String headers = "HTTP/1.1 200 OK\r\n"
                        + "Connection: close\r\n"
                        + "Cache-Control: no-store\r\n"
                        + "Content-Type: application/json; charset=utf-8\r\n"
                        + "Content-Length: " + body.length + "\r\n\r\n";
                out.write(headers.getBytes(StandardCharsets.US_ASCII));
                out.write(body);
                out.flush();
                return;
            }
            if (!"/video".equals(path)) {
                String headers = "HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
                out.write(headers.getBytes(StandardCharsets.US_ASCII));
                out.flush();
                return;
            }
            socket.setSoTimeout(0);
            // Keep at most a small amount of already-encoded video queued in
            // the kernel. Together with FrameHub's latest-frame handoff this
            // prevents a slow link from accumulating hundreds of milliseconds.
            socket.setSendBufferSize(64 * 1024);
            String headers = "HTTP/1.1 200 OK\r\n"
                    + "Connection: close\r\n"
                    + "Cache-Control: no-cache, no-store, must-revalidate\r\n"
                    + "Pragma: no-cache\r\n"
                    + "X-Rigid-Camera-Id: " + deviceId + "\r\n"
                    + "X-Rigid-Camera-App: " + appVersion + "\r\n"
                    + "Content-Type: multipart/x-mixed-replace; boundary=rigidframe\r\n\r\n";
            out.write(headers.getBytes(StandardCharsets.US_ASCII));
            out.flush();
            long sent = 0;
            while (running) {
                FrameHub.Frame frame = hub.awaitAfter(sent);
                if (frame == null) break;
                sent = frame.sequence;
                out.write(BOUNDARY);
                out.write(JPEG_HEADER_PREFIX);
                out.write(Integer.toString(frame.jpeg.length).getBytes(StandardCharsets.US_ASCII));
                out.write(CRLF);
                out.write(CRLF);
                out.write(frame.jpeg);
                out.write(CRLF);
                out.flush();
            }
        } catch (IOException | InterruptedException ignored) {
            // A browser tab closing or the PC stopping is normal.
        } finally {
            clients.remove(socket);
            try { socket.close(); } catch (IOException ignored) { }
        }
    }

    private String readRequestPath(Socket socket) throws IOException {
        socket.setSoTimeout(1500);
        InputStream input = socket.getInputStream();
        ByteArrayOutputStream line = new ByteArrayOutputStream(96);
        for (int count = 0; count < 2048; count++) {
            int value = input.read();
            if (value < 0 || value == '\n') break;
            if (value != '\r') line.write(value);
        }
        String[] parts = line.toString("US-ASCII").trim().split("\\s+");
        if (parts.length < 2 || !"GET".equalsIgnoreCase(parts[0])) return "";
        int query = parts[1].indexOf('?');
        return query >= 0 ? parts[1].substring(0, query) : parts[1];
    }

    private static String escapeJson(String value) {
        if (value == null) return "";
        StringBuilder escaped = new StringBuilder(value.length() + 16);
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            if (c == '\\' || c == '"') escaped.append('\\').append(c);
            else if (c < 0x20 || c > 0x7e) escaped.append(String.format("\\u%04x", (int) c));
            else escaped.append(c);
        }
        return escaped.toString();
    }

    private String infoJson() {
        return "{\"protocol\":\"rigid-camera\",\"protocol_version\":2,"
                + "\"device_id\":\"" + escapeJson(deviceId) + "\","
                + "\"manufacturer\":\"" + escapeJson(manufacturer) + "\","
                + "\"model\":\"" + escapeJson(model) + "\","
                + "\"device\":\"" + escapeJson(device) + "\","
                + "\"app_version\":\"" + escapeJson(appVersion) + "\","
                + "\"port\":" + port + ",\"camera_active\":" + hub.isActive() + "}";
    }

    void stop() {
        running = false;
        ServerSocket current = serverSocket;
        if (current != null) {
            try { current.close(); } catch (IOException ignored) { }
        }
        for (Socket client : clients) {
            try { client.close(); } catch (IOException ignored) { }
        }
        clients.clear();
    }
}
