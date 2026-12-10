package chronos.vis;

import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.function.Predicate;

/**
 * Automated Java integration test for JsonMini, TelemetryFrame, and SimulationClient
 * against a live ChronosRT loopback TCP server (headless, zero GUI required).
 */
public final class ChronosJavaClientTest {
    public static void main(String[] args) throws Exception {
        // 1. Unit check JSON parser & TelemetryFrame
        String sample = "{\"type\":\"telemetry\",\"sim_time_s\":2.5,\"wall_time_s\":2.51,"
                + "\"real_time_factor\":0.996,\"speed_factor\":1.0,\"running\":true,\"paused\":false,"
                + "\"plant_temp_c\":33.25,\"setpoint_c\":35.0,\"ambient_c\":25.0,\"heat_power_w\":60.0,"
                + "\"req_duty\":0.25,\"eff_duty\":1.0,\"controller_state\":\"Normal\","
                + "\"safety_state\":\"FAIL_SAFE\",\"override_active\":true,\"watchdog_ok\":false,"
                + "\"fault_flags\":4,\"fault_names\":[\"WDT_TIMEOUT\"],\"cpu_load_ms\":19.0,"
                + "\"cpu_util_pct\":38.0,\"deadline_misses\":1,\"net_latency_ms\":5.0,"
                + "\"net_jitter_ms\":1.0,\"packet_loss\":0.0,\"delivered_packets\":50,"
                + "\"dropped_packets\":0,\"events\":[\"[2.50s] WDT tripped\"]}";
        TelemetryFrame parsed = TelemetryFrame.parse(sample);
        assertCondition(Math.abs(parsed.simTimeS - 2.5) < 1e-9, "simTimeS mismatch");
        assertCondition("FAIL_SAFE".equals(parsed.safetyState), "safetyState mismatch");
        assertCondition(!parsed.watchdogOk && parsed.overrideActive, "flags mismatch");
        assertCondition(parsed.faultNames.size() == 1 && "WDT_TIMEOUT".equals(parsed.faultNames.get(0)),
                "faultNames mismatch");
        assertCondition(parsed.events.size() == 1, "events mismatch");

        // 2. If `--port <N>` is passed, perform full loopback round-trip against live C++ server
        int port = -1;
        for (int i = 0; i < args.length - 1; i++) {
            if ("--port".equals(args[i])) {
                port = Integer.parseInt(args[i + 1]);
            }
        }
        if (port > 0) {
            BlockingQueue<TelemetryFrame> q = new LinkedBlockingQueue<>();
            try (SimulationClient client = new SimulationClient("127.0.0.1", port, q::offer, null)) {
                client.connect();
                client.sendJsonLine(JsonMini.commandValueJson("set_speed", 20.0));
                client.sendJsonLine(JsonMini.commandJson("start"));
                TelemetryFrame norm = await(q, f -> f.running && "NORMAL".equals(f.safetyState));
                assertCondition(norm.plantTempC >= 24.9, "unexpected temp");

                client.sendJsonLine(JsonMini.commandFaultJson("sensor_disconnect"));
                TelemetryFrame fail = await(q, f -> "FAIL_SAFE".equals(f.safetyState) && f.overrideActive);
                assertCondition(Math.abs(fail.effDuty - 1.0) < 1e-6, "override duty must be 1.0");

                client.sendJsonLine(JsonMini.commandJson("clear_faults"));
                TelemetryFrame rec = await(q, f -> "NORMAL".equals(f.safetyState) && !f.overrideActive);
                assertCondition(rec.watchdogOk, "watchdog expected OK on recovery");

                client.sendJsonLine(JsonMini.commandJson("stop"));
                System.out.println("JAVA_LIVE_TCP_ROUNDTRIP_PASS");
            }
        } else {
            System.out.println("JAVA_UNIT_PARSE_PASS");
        }
    }

    private static TelemetryFrame await(BlockingQueue<TelemetryFrame> q, Predicate<TelemetryFrame> pred)
            throws InterruptedException {
        long deadlineNs = System.nanoTime() + TimeUnit.SECONDS.toNanos(8);
        while (System.nanoTime() < deadlineNs) {
            TelemetryFrame f = q.poll(200, TimeUnit.MILLISECONDS);
            if (f != null && pred.test(f)) {
                return f;
            }
        }
        throw new AssertionError("Timed out awaiting matching TelemetryFrame over TCP");
    }

    private static void assertCondition(boolean ok, String msg) {
        if (!ok) {
            throw new AssertionError(msg);
        }
    }
}
