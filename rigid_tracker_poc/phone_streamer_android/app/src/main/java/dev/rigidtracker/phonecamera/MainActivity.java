package dev.rigidtracker.phonecamera;

import android.Manifest;
import android.app.Activity;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.Context;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.ImageFormat;
import android.graphics.Rect;
import android.graphics.YuvImage;
import android.hardware.Camera;
import android.os.Build;
import android.os.Bundle;
import android.provider.Settings;
import android.view.Gravity;
import android.view.SurfaceHolder;
import android.view.SurfaceView;
import android.view.ViewGroup;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.net.Inet4Address;
import java.net.NetworkInterface;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.Enumeration;
import java.util.List;
import java.util.UUID;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.RejectedExecutionException;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;

/** Camera preview + NV21-to-JPEG encoder + local HTTP MJPEG server. */
public final class MainActivity extends Activity implements SurfaceHolder.Callback,
        Camera.PreviewCallback, MjpegServer.Listener {
    private static final int CAMERA_PERMISSION_REQUEST = 41;
    private static final int HIGH_JPEG_QUALITY = 78;
    private static final int LOW_JPEG_QUALITY = 70;
    private static final String APP_VERSION = "1.2";

    private SurfaceView surfaceView;
    private TextView titleView;
    private TextView statusView;
    private Button copyButton;
    private Button qualityButton;
    private boolean lowLatencyMode = true;
    private volatile int activeJpegQuality = LOW_JPEG_QUALITY;

    private FrameHub hub = new FrameHub();
    private MjpegServer server;
    private String deviceLabel = "Android phone";
    private volatile boolean surfaceReady = false;
    private volatile boolean activityResumed = false;
    private Camera camera;
    private Camera.Size previewSize;
    private int previewBufferSize;
    private String streamUrl = "";
    private volatile long encodedFrames = 0;
    private long lastFpsTime = 0;
    private double measuredFps = 0.0;
    private String activeFocusMode = "default";
    private final ThreadPoolExecutor jpegEncoder = new ThreadPoolExecutor(
            1, 1, 1, TimeUnit.SECONDS, new ArrayBlockingQueue<>(1), new ThreadPoolExecutor.DiscardOldestPolicy());

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        String manufacturer = Build.MANUFACTURER == null ? "Android" : Build.MANUFACTURER.trim();
        String model = Build.MODEL == null ? "Phone" : Build.MODEL.trim();
        deviceLabel = manufacturer + " " + model;
        String androidId = Settings.Secure.getString(getContentResolver(), Settings.Secure.ANDROID_ID);
        if (androidId == null) androidId = Build.FINGERPRINT + Build.DEVICE;
        String deviceId = UUID.nameUUIDFromBytes(("rigid-camera:" + androidId).getBytes(StandardCharsets.UTF_8)).toString();
        server = new MjpegServer(hub, this, deviceId, manufacturer, model, Build.DEVICE, APP_VERSION);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        setContentView(createContentView());
        server.start();
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.CAMERA}, CAMERA_PERMISSION_REQUEST);
        }
    }

    private ViewGroup createContentView() {
        FrameLayout root = new FrameLayout(this);
        root.setBackgroundColor(Color.BLACK);
        surfaceView = new SurfaceView(this);
        surfaceView.getHolder().addCallback(this);
        root.addView(surfaceView, new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));

        LinearLayout panel = new LinearLayout(this);
        panel.setOrientation(LinearLayout.VERTICAL);
        panel.setPadding(24, 14, 24, 14);
        panel.setBackgroundColor(0xD9111820);
        titleView = new TextView(this);
        titleView.setText("Marker Phone Camera\nStarting...");
        titleView.setTextColor(Color.rgb(100, 235, 140));
        titleView.setTextSize(21);
        panel.addView(titleView);
        statusView = new TextView(this);
        statusView.setText("Keep this screen visible. Phone and PC must be on the same Wi-Fi.");
        statusView.setTextColor(Color.WHITE);
        statusView.setTextSize(15);
        panel.addView(statusView);
        copyButton = new Button(this);
        copyButton.setText("Copy stream URL");
        copyButton.setEnabled(false);
        copyButton.setOnClickListener(view -> copyUrl());
        panel.addView(copyButton);
        qualityButton = new Button(this);
        qualityButton.setText("Low latency: 640x480 (tap for 720p)");
        qualityButton.setOnClickListener(view -> toggleQualityMode());
        panel.addView(qualityButton);
        FrameLayout.LayoutParams lp = new FrameLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.TOP | Gravity.START);
        lp.setMargins(18, 18, 18, 18);
        root.addView(panel, lp);
        return root;
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == CAMERA_PERMISSION_REQUEST) {
            if (grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
                tryStartCamera();
            } else {
                statusView.setText("CAMERA permission denied. Restart the app and grant camera access.");
            }
        }
    }

    @Override protected void onResume() {
        super.onResume();
        activityResumed = true;
        hub.setActive(true);
        tryStartCamera();
    }

    @Override protected void onPause() {
        activityResumed = false;
        // Close PC streams and discard the frozen frame. The updated PC client
        // reconnects automatically when onResume publishes fresh JPEGs.
        hub.setActive(false);
        stopCamera();
        super.onPause();
    }

    @Override protected void onDestroy() {
        server.stop();
        hub.close();
        jpegEncoder.shutdownNow();
        super.onDestroy();
    }

    private void tryStartCamera() {
        if (!activityResumed || !surfaceReady || camera != null
                || checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) return;
        try {
            camera = openPreferredCamera();
            if (camera == null) throw new IOException("No rear or front camera found");
            Camera.CameraInfo info = new Camera.CameraInfo();
            Camera.getCameraInfo(cameraIdForChosenCamera, info);
            Camera.Parameters parameters = camera.getParameters();
            previewSize = choosePreviewSize(parameters.getSupportedPreviewSizes(), lowLatencyMode);
            activeJpegQuality = lowLatencyMode ? LOW_JPEG_QUALITY : HIGH_JPEG_QUALITY;
            parameters.setPreviewSize(previewSize.width, previewSize.height);
            parameters.setPreviewFormat(ImageFormat.NV21);
            activeFocusMode = configureFocusMode(parameters);
            camera.setParameters(parameters);
            camera.setDisplayOrientation(info.orientation == 270 ? 180 : 0);
            camera.setPreviewDisplay(surfaceView.getHolder());
            previewBufferSize = previewSize.width * previewSize.height * ImageFormat.getBitsPerPixel(ImageFormat.NV21) / 8;
            for (int i = 0; i < 3; i++) camera.addCallbackBuffer(new byte[previewBufferSize]);
            camera.setPreviewCallbackWithBuffer(this);
            camera.startPreview();
            if (Camera.Parameters.FOCUS_MODE_AUTO.equals(activeFocusMode)) {
                // Legacy devices without a continuous mode still get an
                // explicit autofocus pass after preview starts.
                camera.autoFocus((success, autoFocusCamera) -> { });
            }
            lastFpsTime = System.nanoTime();
            statusView.setText(String.format(java.util.Locale.US,
                    "Streaming rear camera %dx%d as MJPEG (%s focus, %s mode).",
                    previewSize.width, previewSize.height, activeFocusMode, lowLatencyMode ? "low-latency" : "high-detail"));
        } catch (Exception error) {
            stopCamera();
            statusView.setText("Camera start failed: " + error.getMessage());
        }
    }

    private int cameraIdForChosenCamera = -1;

    /** Prefer continuous video focus; never overwrite with an unsupported mode. */
    private static String configureFocusMode(Camera.Parameters parameters) {
        List<String> supported = parameters.getSupportedFocusModes();
        if (supported == null) return "default";
        String[] preference = {
                Camera.Parameters.FOCUS_MODE_CONTINUOUS_VIDEO,
                Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE,
                Camera.Parameters.FOCUS_MODE_AUTO,
                Camera.Parameters.FOCUS_MODE_MACRO
        };
        for (String candidate : preference) {
            if (supported.contains(candidate)) {
                parameters.setFocusMode(candidate);
                return candidate;
            }
        }
        return "default";
    }

    private void toggleQualityMode() {
        lowLatencyMode = !lowLatencyMode;
        qualityButton.setText(lowLatencyMode
                ? "Low latency: 640x480 (tap for 720p)"
                : "High detail: up to 1280x720 (tap for low latency)");
        if (activityResumed && surfaceReady) {
            stopCamera();
            tryStartCamera();
        }
    }

    private Camera openPreferredCamera() {
        int number = Camera.getNumberOfCameras();
        Camera.CameraInfo info = new Camera.CameraInfo();
        int rear = -1, front = -1;
        for (int id = 0; id < number; id++) {
            Camera.getCameraInfo(id, info);
            if (info.facing == Camera.CameraInfo.CAMERA_FACING_BACK && rear < 0) rear = id;
            if (info.facing == Camera.CameraInfo.CAMERA_FACING_FRONT && front < 0) front = id;
        }
        int selected = rear >= 0 ? rear : front;
        cameraIdForChosenCamera = selected;
        return selected >= 0 ? Camera.open(selected) : null;
    }

    private static Camera.Size choosePreviewSize(List<Camera.Size> sizes, boolean lowLatency) {
        List<Camera.Size> usable = new ArrayList<>();
        for (Camera.Size size : sizes) {
            int width = Math.max(size.width, size.height);
            int height = Math.min(size.width, size.height);
            if (lowLatency) {
                if (width >= 640 && width <= 800 && height >= 360 && height <= 600) usable.add(size);
            } else if (width >= 640 && width <= 1280 && height >= 360) {
                usable.add(size);
            }
        }
        if (usable.isEmpty()) usable.addAll(sizes);
        double targetPixels = lowLatency ? 640.0 * 480.0 : 1280.0 * 720.0;
        double targetAspect = lowLatency ? 4.0 / 3.0 : 16.0 / 9.0;
        usable.sort(Comparator.comparingDouble(size -> {
            int width = Math.max(size.width, size.height);
            int height = Math.min(size.width, size.height);
            double aspectPenalty = Math.abs((double) width / height - targetAspect) * 3.0;
            return Math.abs(Math.log((width * (double) height) / targetPixels)) + aspectPenalty;
        }));
        return usable.get(0);
    }

    @Override public void onPreviewFrame(byte[] data, Camera sourceCamera) {
        if (data == null || previewSize == null) return;
        // Copy and immediately recycle the camera buffer. JPEG compression runs
        // on one worker; if it cannot keep up, at most one old queued frame is
        // discarded so latency does not grow without bound.
        byte[] nv21 = Arrays.copyOf(data, previewBufferSize);
        Camera source = camera;
        if (source != null) {
            try { source.addCallbackBuffer(data); } catch (RuntimeException ignored) { }
        }
        final int width = previewSize.width;
        final int height = previewSize.height;
        try {
            jpegEncoder.execute(() -> encodeAndPublish(nv21, width, height));
        } catch (RejectedExecutionException ignored) { }
    }

    private void encodeAndPublish(byte[] nv21, int width, int height) {
        try {
            YuvImage yuv = new YuvImage(nv21, ImageFormat.NV21, width, height, null);
            ByteArrayOutputStream jpeg = new ByteArrayOutputStream(262144);
            if (yuv.compressToJpeg(new Rect(0, 0, width, height), activeJpegQuality, jpeg)) {
                hub.publish(jpeg.toByteArray());
                encodedFrames++;
                long now = System.nanoTime();
                if (now - lastFpsTime >= 1_000_000_000L) {
                    measuredFps = encodedFrames * 1e9 / (now - lastFpsTime);
                    encodedFrames = 0;
                    lastFpsTime = now;
                    runOnUiThread(() -> updateStreamText());
                }
            }
        } catch (RuntimeException error) {
            runOnUiThread(() -> statusView.setText("Frame encode error: " + error.getMessage()));
        }
    }

    @Override public void surfaceCreated(SurfaceHolder holder) {
        surfaceReady = true;
        tryStartCamera();
    }

    @Override public void surfaceChanged(SurfaceHolder holder, int format, int width, int height) { }

    @Override public void surfaceDestroyed(SurfaceHolder holder) {
        surfaceReady = false;
        stopCamera();
    }

    private void stopCamera() {
        Camera current = camera;
        camera = null;
        if (current != null) {
            try { current.setPreviewCallback(null); } catch (RuntimeException ignored) { }
            try { current.stopPreview(); } catch (RuntimeException ignored) { }
            current.release();
        }
    }

    @Override public void onListening(int listeningPort) {
        runOnUiThread(() -> {
            String address = findLocalIpv4();
            streamUrl = address == null
                    ? "Phone IP not found; connect Wi-Fi and check network"
                    : "http://" + address + ":" + listeningPort + "/video";
            copyButton.setEnabled(address != null);
            updateStreamText();
        });
    }

    @Override public void onError(String message) {
        runOnUiThread(() -> {
            titleView.setText("Marker Phone Camera\nServer error");
            statusView.setText(message);
        });
    }

    private void updateStreamText() {
        if (streamUrl.isEmpty()) return;
        titleView.setText("Marker Phone Camera " + APP_VERSION + " · " + deviceLabel + "\n" + streamUrl);
        String resolution = previewSize == null ? "waiting for camera" : previewSize.width + "x" + previewSize.height;
        statusView.setText(String.format(java.util.Locale.US,
                "%s | encoded %.1f fps | focus %s | %s\nPC: run_tracker.py --url %s --calibration phone_calibration.json",
                resolution, measuredFps, activeFocusMode, lowLatencyMode ? "low-latency" : "high-detail", streamUrl));
    }

    private void copyUrl() {
        if (streamUrl.isEmpty()) return;
        ClipboardManager clipboard = (ClipboardManager) getSystemService(Context.CLIPBOARD_SERVICE);
        clipboard.setPrimaryClip(ClipData.newPlainText("MJPEG URL", streamUrl));
        copyButton.setText("Copied");
    }

    /** Enumerate site-local IPv4 instead of assuming Wi-Fi is the only active interface. */
    private static String findLocalIpv4() {
        try {
            Enumeration<NetworkInterface> interfaces = NetworkInterface.getNetworkInterfaces();
            for (NetworkInterface network : Collections.list(interfaces)) {
                if (!network.isUp() || network.isLoopback()) continue;
                String name = network.getName().toLowerCase(java.util.Locale.ROOT);
                if (!(name.startsWith("wlan") || name.startsWith("ap") || name.startsWith("wifi"))) continue;
                for (java.net.InetAddress address : Collections.list(network.getInetAddresses())) {
                    if (address instanceof Inet4Address && address.isSiteLocalAddress()) return address.getHostAddress();
                }
            }
            // Some phones name Wi-Fi interfaces differently. Accept any non-loopback site-local IPv4.
            for (NetworkInterface network : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                if (!network.isUp() || network.isLoopback()) continue;
                for (java.net.InetAddress address : Collections.list(network.getInetAddresses())) {
                    if (address instanceof Inet4Address && address.isSiteLocalAddress()) return address.getHostAddress();
                }
            }
        } catch (Exception ignored) { }
        return null;
    }
}
