package chronos.vis;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.function.Consumer;

/**
 * Decoupled background TCP reader & command sender communicating with `chronos_live_server`.
 * Runs socket I/O off the UI thread cleanly.
 */
public final class SimulationClient implements AutoCloseable {
    private final String host;
    private final int port;
    private final Consumer<TelemetryFrame> onFrame;
    private final Consumer<String> onStatus;

    private volatile boolean active = false;
    private Socket socket;
    private BufferedWriter writer;
    private Thread readerThread;

    public SimulationClient(
            String host,
            int port,
            Consumer<TelemetryFrame> onFrame,
            Consumer<String> onStatus) {
        this.host = host;
        this.port = port;
        this.onFrame = onFrame;
        this.onStatus = onStatus;
    }

    public void connect() throws IOException {
        if (active) {
            return;
        }
        Socket s = new Socket();
        s.connect(new InetSocketAddress(host, port), 3000);
        s.setTcpNoDelay(true);
        synchronized (this) {
            this.socket = s;
            this.writer = new BufferedWriter(new OutputStreamWriter(s.getOutputStream(), StandardCharsets.UTF_8));
            this.active = true;
        }

        readerThread = new Thread(() -> readLoop(s), "chronos-tcp-reader");
        readerThread.setDaemon(true);
        readerThread.start();
        if (onStatus != null) {
            onStatus.accept("Connected to " + host + ":" + port);
        }
    }

    private void readLoop(Socket s) {
        try (BufferedReader br =
                     new BufferedReader(new InputStreamReader(s.getInputStream(), StandardCharsets.UTF_8))) {
            String line;
            while (active && (line = br.readLine()) != null) {
                if (line.isEmpty()) {
                    continue;
                }
                try {
                    TelemetryFrame frame = TelemetryFrame.parse(line);
                    if (onFrame != null) {
                        onFrame.accept(frame);
                    }
                } catch (RuntimeException parseErr) {
                    if (onStatus != null) {
                        onStatus.accept("JSON parse error: " + parseErr.getMessage());
                    }
                }
            }
        } catch (IOException ex) {
            if (active && onStatus != null) {
                onStatus.accept("TCP connection closed: " + ex.getMessage());
            }
        } finally {
            active = false;
        }
    }

    public synchronized boolean sendJsonLine(String jsonLine) {
        if (!active || writer == null) {
            return false;
        }
        try {
            writer.write(jsonLine);
            writer.newLine();
            writer.flush();
            return true;
        } catch (IOException ex) {
            if (onStatus != null) {
                onStatus.accept("Send failed: " + ex.getMessage());
            }
            return false;
        }
    }

    @Override
    public void close() {
        active = false;
        synchronized (this) {
            if (socket != null) {
                try {
                    socket.close();
                } catch (IOException ignored) {
                }
                socket = null;
                writer = null;
            }
        }
        if (readerThread != null && Thread.currentThread() != readerThread) {
            try {
                readerThread.join(1000);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }
    }
}
