package dev.rigidtracker.phonecamera;

/** Latest-frame handoff. Slow clients skip stale frames instead of delaying the camera. */
final class FrameHub {
    static final class Frame {
        final long sequence;
        final byte[] jpeg;

        Frame(long sequence, byte[] jpeg) {
            this.sequence = sequence;
            this.jpeg = jpeg;
        }
    }

    private boolean running = true;
    private boolean active = false;
    private long sequence = 0;
    private byte[] latest = null;

    synchronized void publish(byte[] jpeg) {
        if (!running || !active) return;
        latest = jpeg;
        sequence++;
        notifyAll();
    }

    synchronized Frame awaitAfter(long previousSequence) throws InterruptedException {
        while (running && active && (latest == null || sequence <= previousSequence)) {
            wait();
        }
        if (!running || !active) return null;
        return new Frame(sequence, latest);
    }

    /** Pause closes existing stream sockets instead of replaying the last frozen frame. */
    synchronized void setActive(boolean value) {
        active = value;
        if (!value) {
            // Camera resume starts a new generation. A new client must wait for
            // a genuinely new JPEG instead of immediately receiving an old one.
            latest = null;
            sequence = 0;
        }
        notifyAll();
    }

    synchronized boolean isActive() {
        return running && active;
    }

    synchronized void close() {
        running = false;
        notifyAll();
    }
}
