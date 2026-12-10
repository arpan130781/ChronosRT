package chronos.vis;

import javafx.application.Application;
import javafx.application.Platform;
import javafx.collections.FXCollections;
import javafx.geometry.Insets;
import javafx.geometry.Pos;
import javafx.scene.Scene;
import javafx.scene.chart.LineChart;
import javafx.scene.chart.NumberAxis;
import javafx.scene.chart.XYChart;
import javafx.scene.control.Button;
import javafx.scene.control.ComboBox;
import javafx.scene.control.Label;
import javafx.scene.control.ListView;
import javafx.scene.control.Separator;
import javafx.scene.control.Slider;
import javafx.scene.control.Spinner;
import javafx.scene.control.TextField;
import javafx.scene.layout.BorderPane;
import javafx.scene.layout.GridPane;
import javafx.scene.layout.HBox;
import javafx.scene.layout.Priority;
import javafx.scene.layout.VBox;
import javafx.scene.text.Font;
import javafx.scene.text.FontWeight;
import javafx.stage.Stage;

import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * ChronosRT Interactive JavaFX Monitoring & Control Dashboard (Module M).
 *
 * All socket decoding happens on SimulationClient's background reader thread;
 * UI node mutations run solely on the JavaFX Application Thread via Platform.runLater().
 */
public final class ChronosDashboardApp extends Application {
    private static final int MAX_CHART_POINTS = 240;

    private SimulationClient client;

    // Telemetry Readouts
    private final Label connStatusLbl = new Label("Disconnected");
    private final Label simTimeLbl = metricValue("0.00 s");
    private final Label wallTimeLbl = metricValue("0.00 s");
    private final Label simSpeedLbl = metricValue("1.0x (RTF 0.00)");
    private final Label plantTempLbl = metricValue("25.00 C");
    private final Label setpointLbl = metricValue("35.00 C");
    private final Label ambientLbl = metricValue("25.00 C");
    private final Label dutyLbl = metricValue("0.0% / Eff 0.0%");
    private final Label controllerStateLbl = metricValue("Normal");
    private final Label safetyStateLbl = metricValue("INITIALIZE");
    private final Label watchdogLbl = metricValue("OK");
    private final Label faultFlagsLbl = metricValue("0x0000 (None)");
    private final Label cpuUtilLbl = metricValue("38.0%");
    private final Label deadlineMissLbl = metricValue("0");
    private final Label netLatencyLbl = metricValue("0.0 ms");
    private final Label netJitterLbl = metricValue("0.0 ms");

    // Live Chart Series
    private final XYChart.Series<Number, Number> tempSeries = new XYChart.Series<>();
    private final XYChart.Series<Number, Number> setpointSeries = new XYChart.Series<>();
    private final XYChart.Series<Number, Number> ambientSeries = new XYChart.Series<>();
    private final XYChart.Series<Number, Number> effDutyScaledSeries = new XYChart.Series<>();

    // Scrolling Timestamped Event Log
    private final ListView<String> eventListView = new ListView<>();

    private double lastPlottedSimT = -1.0;

    private static Label metricValue(String initial) {
        Label lbl = new Label(initial);
        lbl.setFont(Font.font("System", FontWeight.BOLD, 13));
        return lbl;
    }

    @Override
    public void start(Stage stage) {
        List<String> args = getParameters().getRaw();
        String defaultHost = "127.0.0.1";
        int defaultPort = 9090;
        for (int i = 0; i < args.size() - 1; i++) {
            if ("--host".equals(args.get(i))) {
                defaultHost = args.get(i + 1);
            } else if ("--port".equals(args.get(i))) {
                defaultPort = Integer.parseInt(args.get(i + 1));
            }
        }

        BorderPane root = new BorderPane();
        root.setPadding(new Insets(12));
        root.setStyle("-fx-background-color: #f4f6f9;");

        root.setTop(buildHeaderBar(defaultHost, defaultPort));
        root.setLeft(buildTelemetryPanel());
        root.setCenter(buildChartAndLogPanel());
        root.setRight(buildControlPanel());

        Scene scene = new Scene(root, 1380, 820);
        stage.setTitle("ChronosRT — DEVS & Verilator RTL Co-Simulation Dashboard");
        stage.setScene(scene);
        stage.show();

        connectClient(defaultHost, defaultPort);
    }

    private HBox buildHeaderBar(String hostDefault, int portDefault) {
        Label title = new Label("ChronosRT Live Control & Safety Telemetry");
        title.setFont(Font.font("System", FontWeight.BOLD, 17));

        TextField hostField = new TextField(hostDefault);
        hostField.setPrefWidth(115);
        TextField portField = new TextField(String.valueOf(portDefault));
        portField.setPrefWidth(70);
        Button connectBtn = new Button("Reconnect");
        connectBtn.setOnAction(e -> {
            try {
                connectClient(hostField.getText().trim(), Integer.parseInt(portField.getText().trim()));
            } catch (NumberFormatException ex) {
                appendLog("[UI] Invalid TCP port number");
            }
        });

        connStatusLbl.setStyle("-fx-text-fill: #1f4e78; -fx-font-weight: bold;");

        HBox bar = new HBox(12, title, new Separator(), new Label("Host:"), hostField, new Label("Port:"),
                portField, connectBtn, connStatusLbl);
        bar.setAlignment(Pos.CENTER_LEFT);
        bar.setPadding(new Insets(0, 0, 10, 0));
        return bar;
    }

    private VBox buildTelemetryPanel() {
        GridPane grid = new GridPane();
        grid.setHgap(12);
        grid.setVgap(8);

        int r = 0;
        addMetricRow(grid, r++, "Simulation Time:", simTimeLbl);
        addMetricRow(grid, r++, "Host Wall Time:", wallTimeLbl);
        addMetricRow(grid, r++, "Sim Speed / RTF:", simSpeedLbl);
        addMetricRow(grid, r++, "Plant Temp:", plantTempLbl);
        addMetricRow(grid, r++, "Setpoint:", setpointLbl);
        addMetricRow(grid, r++, "Ambient Temp:", ambientLbl);
        addMetricRow(grid, r++, "Duty (Req / Eff):", dutyLbl);
        addMetricRow(grid, r++, "Controller State:", controllerStateLbl);
        addMetricRow(grid, r++, "FPGA Safety FSM:", safetyStateLbl);
        addMetricRow(grid, r++, "Watchdog Status:", watchdogLbl);
        addMetricRow(grid, r++, "Fault Flags:", faultFlagsLbl);
        addMetricRow(grid, r++, "Virtual CPU Util:", cpuUtilLbl);
        addMetricRow(grid, r++, "Deadline Misses:", deadlineMissLbl);
        addMetricRow(grid, r++, "Network Latency:", netLatencyLbl);
        addMetricRow(grid, r, "Network Jitter:", netJitterLbl);

        Label hdr = new Label("Live Telemetry");
        hdr.setFont(Font.font("System", FontWeight.BOLD, 14));
        VBox box = new VBox(10, hdr, new Separator(), grid);
        box.setPadding(new Insets(12));
        box.setPrefWidth(295);
        box.setStyle("-fx-background-color: white; -fx-border-color: #d0d7de; -fx-border-radius: 6;");
        return box;
    }

    private static void addMetricRow(GridPane grid, int row, String name, Label valueLbl) {
        Label k = new Label(name);
        k.setStyle("-fx-text-fill: #4b5563;");
        grid.add(k, 0, row);
        grid.add(valueLbl, 1, row);
    }

    private VBox buildChartAndLogPanel() {
        NumberAxis xAxis = new NumberAxis();
        xAxis.setLabel("Simulation Time [s]");
        xAxis.setForceZeroInRange(false);
        NumberAxis yAxis = new NumberAxis(0.0, 60.0, 5.0);
        yAxis.setLabel("Temperature [degC] / Scaled Duty (0-50 = 0-100%)");

        LineChart<Number, Number> chart = new LineChart<>(xAxis, yAxis);
        chart.setTitle("Closed-Loop Plant Thermal & Safety Override Response");
        chart.setCreateSymbols(false);
        chart.setAnimated(false);

        tempSeries.setName("Plant Temp [degC]");
        setpointSeries.setName("Setpoint [degC]");
        ambientSeries.setName("Ambient [degC]");
        effDutyScaledSeries.setName("Eff Cooling [0.5 * %]");
        chart.getData().add(tempSeries);
        chart.getData().add(setpointSeries);
        chart.getData().add(ambientSeries);
        chart.getData().add(effDutyScaledSeries);
        VBox.setVgrow(chart, Priority.ALWAYS);

        Label logHdr = new Label("Timestamped Event & Fault Log");
        logHdr.setFont(Font.font("System", FontWeight.BOLD, 13));
        eventListView.setPrefHeight(190);

        VBox center = new VBox(8, chart, logHdr, eventListView);
        center.setPadding(new Insets(0, 12, 0, 12));
        return center;
    }

    private VBox buildControlPanel() {
        Label hdr = new Label("Simulation & Fault Controls");
        hdr.setFont(Font.font("System", FontWeight.BOLD, 14));

        Button startBtn = new Button("Start");
        Button pauseBtn = new Button("Pause");
        Button resumeBtn = new Button("Resume");
        Button stopBtn = new Button("Stop");
        startBtn.setOnAction(e -> send(JsonMini.commandJson("start")));
        pauseBtn.setOnAction(e -> send(JsonMini.commandJson("pause")));
        resumeBtn.setOnAction(e -> send(JsonMini.commandJson("resume")));
        stopBtn.setOnAction(e -> send(JsonMini.commandJson("stop")));
        HBox runRow = new HBox(6, startBtn, pauseBtn, resumeBtn, stopBtn);

        ComboBox<Double> speedBox = new ComboBox<>(FXCollections.observableArrayList(0.5, 1.0, 2.0, 5.0, 10.0));
        speedBox.setValue(1.0);
        speedBox.setOnAction(e -> send(JsonMini.commandValueJson("set_speed", speedBox.getValue())));
        HBox speedRow = new HBox(8, new Label("Sim Speed (x):"), speedBox);
        speedRow.setAlignment(Pos.CENTER_LEFT);

        Spinner<Double> spSpinner = new Spinner<>(15.0, 65.0, 35.0, 1.0);
        spSpinner.setEditable(true);
        spSpinner.setPrefWidth(90);
        Button applySpBtn = new Button("Apply SP");
        applySpBtn.setOnAction(e -> send(JsonMini.commandValueJson("set_setpoint", spSpinner.getValue())));
        HBox spRow = new HBox(8, new Label("Setpoint [C]:"), spSpinner, applySpBtn);
        spRow.setAlignment(Pos.CENTER_LEFT);

        Slider heatSlider = new Slider(10.0, 120.0, 60.0);
        heatSlider.setShowTickLabels(true);
        heatSlider.setMajorTickUnit(30.0);
        Label heatVal = new Label("Heat Generation: 60 W");
        heatSlider.valueProperty().addListener((obs, o, n) -> {
            heatVal.setText(String.format(Locale.US, "Heat Generation: %.0f W", n.doubleValue()));
            if (!heatSlider.isValueChanging()) {
                send(JsonMini.commandValueJson("set_heat_power", n.doubleValue()));
            }
        });
        heatSlider.setOnMouseReleased(e -> send(JsonMini.commandValueJson("set_heat_power", heatSlider.getValue())));

        Slider latencySlider = new Slider(0.0, 100.0, 0.0);
        latencySlider.setShowTickLabels(true);
        latencySlider.setMajorTickUnit(25.0);
        Label latVal = new Label("Network Latency: 0 ms");
        latencySlider.valueProperty().addListener((obs, o, n) ->
                latVal.setText(String.format(Locale.US, "Network Latency: %.0f ms", n.doubleValue())));
        latencySlider.setOnMouseReleased(e -> send(JsonMini.commandValueJson("set_net_latency_ms", latencySlider.getValue())));

        Slider lossSlider = new Slider(0.0, 60.0, 0.0);
        lossSlider.setShowTickLabels(true);
        lossSlider.setMajorTickUnit(20.0);
        Label lossVal = new Label("Packet Loss: 0%");
        lossSlider.valueProperty().addListener((obs, o, n) ->
                lossVal.setText(String.format(Locale.US, "Packet Loss: %.0f%%", n.doubleValue())));
        lossSlider.setOnMouseReleased(e -> send(JsonMini.commandValueJson("set_packet_loss", lossSlider.getValue() / 100.0)));

        Slider cpuSlider = new Slider(0.0, 40.0, 0.0);
        cpuSlider.setShowTickLabels(true);
        cpuSlider.setMajorTickUnit(10.0);
        Label cpuVal = new Label("Extra Controller CPU Load: 0 ms");
        cpuSlider.valueProperty().addListener((obs, o, n) ->
                cpuVal.setText(String.format(Locale.US, "Extra Controller CPU Load: %.0f ms", n.doubleValue())));
        cpuSlider.setOnMouseReleased(e -> send(JsonMini.commandValueJson("set_cpu_load_ms", cpuSlider.getValue())));

        ComboBox<String> faultBox = new ComboBox<>(FXCollections.observableArrayList(
                "sensor_disconnect",
                "sensor_freeze",
                "sensor_out_of_range",
                "missing_heartbeat",
                "controller_freeze",
                "controller_deadline_miss",
                "fpga_sw_fault",
                "can_blackout"));
        faultBox.setValue("sensor_disconnect");

        Button injectBtn = new Button("Inject Fault");
        injectBtn.setStyle("-fx-background-color: #d9534f; -fx-text-fill: white; -fx-font-weight: bold;");
        injectBtn.setOnAction(e -> send(JsonMini.commandFaultJson(faultBox.getValue())));

        Button clearBtn = new Button("Clear Faults");
        clearBtn.setOnAction(e -> send(JsonMini.commandJson("clear_faults")));

        Button resetBtn = new Button("Controller Soft Reset");
        resetBtn.setOnAction(e -> send(JsonMini.commandJson("controller_reset")));

        HBox faultBtns = new HBox(8, injectBtn, clearBtn);

        VBox box = new VBox(
                9,
                hdr,
                new Separator(),
                runRow,
                speedRow,
                spRow,
                heatVal,
                heatSlider,
                latVal,
                latencySlider,
                lossVal,
                lossSlider,
                cpuVal,
                cpuSlider,
                new Separator(),
                new Label("Fault Scenario:"),
                faultBox,
                faultBtns,
                resetBtn);
        box.setPadding(new Insets(12));
        box.setPrefWidth(310);
        box.setStyle("-fx-background-color: white; -fx-border-color: #d0d7de; -fx-border-radius: 6;");
        return box;
    }

    private void connectClient(String host, int port) {
        if (client != null) {
            client.close();
        }
        client = new SimulationClient(
                host,
                port,
                frame -> Platform.runLater(() -> applyTelemetry(frame)),
                status -> Platform.runLater(() -> {
                    connStatusLbl.setText(status);
                    appendLog("[TCP] " + status);
                }));
        Thread connector = new Thread(() -> {
            try {
                client.connect();
            } catch (IOException ex) {
                Platform.runLater(() -> {
                    connStatusLbl.setText("Disconnected (" + ex.getMessage() + ")");
                    appendLog("[TCP] Connect error: " + ex.getMessage());
                });
            }
        }, "chronos-tcp-connect");
        connector.setDaemon(true);
        connector.start();
    }

    private void send(String json) {
        if (client == null || !client.sendJsonLine(json)) {
            appendLog("[UI] Not connected to server; command skipped");
        }
    }

    private void applyTelemetry(TelemetryFrame f) {
        simTimeLbl.setText(String.format(Locale.US, "%.2f s", f.simTimeS));
        wallTimeLbl.setText(String.format(Locale.US, "%.2f s", f.wallTimeS));
        simSpeedLbl.setText(String.format(Locale.US, "%.1fx (RTF %.2f)", f.speedFactor, f.realTimeFactor));
        plantTempLbl.setText(String.format(Locale.US, "%.2f C", f.plantTempC));
        setpointLbl.setText(String.format(Locale.US, "%.2f C", f.setpointC));
        ambientLbl.setText(String.format(Locale.US, "%.2f C", f.ambientC));
        dutyLbl.setText(String.format(Locale.US, "%.1f%% / Eff %.1f%%", f.reqDuty * 100.0, f.effDuty * 100.0));
        controllerStateLbl.setText(f.controllerState);

        safetyStateLbl.setText(f.safetyState);
        if ("FAIL_SAFE".equals(f.safetyState)) {
            safetyStateLbl.setStyle("-fx-text-fill: #c62828; -fx-font-weight: bold;");
        } else if ("WARNING".equals(f.safetyState)) {
            safetyStateLbl.setStyle("-fx-text-fill: #ef6c00; -fx-font-weight: bold;");
        } else if ("NORMAL".equals(f.safetyState)) {
            safetyStateLbl.setStyle("-fx-text-fill: #2e7d32; -fx-font-weight: bold;");
        } else {
            safetyStateLbl.setStyle("-fx-text-fill: #4b5563; -fx-font-weight: bold;");
        }

        watchdogLbl.setText(f.watchdogOk ? "OK" : "EXPIRED");
        watchdogLbl.setStyle(f.watchdogOk ? "-fx-text-fill: #2e7d32; -fx-font-weight: bold;"
                                          : "-fx-text-fill: #c62828; -fx-font-weight: bold;");

        String fNames = f.faultNames.isEmpty() ? "None" : String.join(", ", f.faultNames);
        faultFlagsLbl.setText(String.format(Locale.US, "0x%02X (%s)", f.faultFlags, fNames));
        cpuUtilLbl.setText(String.format(Locale.US, "%.1f%%", f.cpuUtilPct));
        deadlineMissLbl.setText(String.valueOf(f.deadlineMisses));
        netLatencyLbl.setText(String.format(Locale.US, "%.1f ms", f.netLatencyMs));
        netJitterLbl.setText(String.format(Locale.US, "%.1f ms", f.netJitterMs));

        if (f.running && f.simTimeS < lastPlottedSimT) {
            tempSeries.getData().clear();
            setpointSeries.getData().clear();
            ambientSeries.getData().clear();
            effDutyScaledSeries.getData().clear();
        }
        if (f.running && f.simTimeS > lastPlottedSimT + 1e-4) {
            lastPlottedSimT = f.simTimeS;
            tempSeries.getData().add(new XYChart.Data<>(f.simTimeS, f.plantTempC));
            setpointSeries.getData().add(new XYChart.Data<>(f.simTimeS, f.setpointC));
            ambientSeries.getData().add(new XYChart.Data<>(f.simTimeS, f.ambientC));
            effDutyScaledSeries.getData().add(new XYChart.Data<>(f.simTimeS, f.effDuty * 50.0));
            trimSeries(tempSeries);
            trimSeries(setpointSeries);
            trimSeries(ambientSeries);
            trimSeries(effDutyScaledSeries);
        }

        for (String ev : f.events) {
            appendLog(ev);
        }
    }

    private static void trimSeries(XYChart.Series<Number, Number> s) {
        if (s.getData().size() > MAX_CHART_POINTS) {
            s.getData().remove(0);
        }
    }

    private void appendLog(String msg) {
        eventListView.getItems().add(msg);
        if (eventListView.getItems().size() > 150) {
            eventListView.getItems().remove(0);
        }
        eventListView.scrollTo(eventListView.getItems().size() - 1);
    }

    @Override
    public void stop() {
        if (client != null) {
            client.close();
        }
    }

    public static void main(String[] args) {
        launch(args);
    }
}
