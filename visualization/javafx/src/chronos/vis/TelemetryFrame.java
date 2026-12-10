package chronos.vis;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;

/**
 * Immutable telemetry snapshot parsed from ChronosRT TCP JSON frames.
 */
public final class TelemetryFrame {
    public final double simTimeS;
    public final double wallTimeS;
    public final double realTimeFactor;
    public final double speedFactor;
    public final boolean running;
    public final boolean paused;

    public final double plantTempC;
    public final double setpointC;
    public final double ambientC;
    public final double heatPowerW;
    public final double reqDuty;
    public final double effDuty;

    public final String controllerState;
    public final String safetyState;
    public final boolean overrideActive;
    public final boolean watchdogOk;
    public final int faultFlags;
    public final List<String> faultNames;

    public final double cpuLoadMs;
    public final double cpuUtilPct;
    public final long deadlineMisses;

    public final double netLatencyMs;
    public final double netJitterMs;
    public final double packetLoss;
    public final long deliveredPackets;
    public final long droppedPackets;

    public final List<String> events;

    private TelemetryFrame(Map<String, Object> m) {
        this.simTimeS = asDouble(m, "sim_time_s", 0.0);
        this.wallTimeS = asDouble(m, "wall_time_s", 0.0);
        this.realTimeFactor = asDouble(m, "real_time_factor", 0.0);
        this.speedFactor = asDouble(m, "speed_factor", 1.0);
        this.running = asBool(m, "running", false);
        this.paused = asBool(m, "paused", false);

        this.plantTempC = asDouble(m, "plant_temp_c", 25.0);
        this.setpointC = asDouble(m, "setpoint_c", 35.0);
        this.ambientC = asDouble(m, "ambient_c", 25.0);
        this.heatPowerW = asDouble(m, "heat_power_w", 60.0);
        this.reqDuty = asDouble(m, "req_duty", 0.0);
        this.effDuty = asDouble(m, "eff_duty", 0.0);

        this.controllerState = asString(m, "controller_state", "Normal");
        this.safetyState = asString(m, "safety_state", "INITIALIZE");
        this.overrideActive = asBool(m, "override_active", false);
        this.watchdogOk = asBool(m, "watchdog_ok", true);
        this.faultFlags = (int) Math.round(asDouble(m, "fault_flags", 0.0));
        this.faultNames = asStringList(m, "fault_names");

        this.cpuLoadMs = asDouble(m, "cpu_load_ms", 19.0);
        this.cpuUtilPct = asDouble(m, "cpu_util_pct", 38.0);
        this.deadlineMisses = Math.round(asDouble(m, "deadline_misses", 0.0));

        this.netLatencyMs = asDouble(m, "net_latency_ms", 0.0);
        this.netJitterMs = asDouble(m, "net_jitter_ms", 0.0);
        this.packetLoss = asDouble(m, "packet_loss", 0.0);
        this.deliveredPackets = Math.round(asDouble(m, "delivered_packets", 0.0));
        this.droppedPackets = Math.round(asDouble(m, "dropped_packets", 0.0));

        this.events = asStringList(m, "events");
    }

    public static TelemetryFrame parse(String jsonLine) {
        return new TelemetryFrame(JsonMini.parseObject(jsonLine));
    }

    private static double asDouble(Map<String, Object> m, String key, double defVal) {
        Object v = m.get(key);
        return (v instanceof Number) ? ((Number) v).doubleValue() : defVal;
    }

    private static boolean asBool(Map<String, Object> m, String key, boolean defVal) {
        Object v = m.get(key);
        return (v instanceof Boolean) ? (Boolean) v : defVal;
    }

    private static String asString(Map<String, Object> m, String key, String defVal) {
        Object v = m.get(key);
        return (v instanceof String) ? (String) v : defVal;
    }

    private static List<String> asStringList(Map<String, Object> m, String key) {
        Object v = m.get(key);
        if (!(v instanceof List<?>)) {
            return Collections.emptyList();
        }
        List<String> out = new ArrayList<>();
        for (Object item : (List<?>) v) {
            if (item != null) {
                out.add(String.valueOf(item));
            }
        }
        return Collections.unmodifiableList(out);
    }
}
