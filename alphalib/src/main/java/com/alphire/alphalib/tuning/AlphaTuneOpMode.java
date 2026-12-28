package com.alphire.alphalib.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/**
 * Companion OpMode automatically registered by {@link AlphaTune} so teams can tune drivetrains
 * directly from {@code http://192.168.43.1:26456} (started either from the web UI or Driver Station).
 */
public class AlphaTuneOpMode extends OpMode {

    @Override
    public void init() {
        AlphaTune tune = AlphaTune.getInstance();
        tune.startServerSafe(AlphaTune.DEFAULT_PORT);
        tune.attachHardware(hardwareMap, false);
        telemetry.addData("AlphaTune URL", "http://192.168.43.1:" + tune.getPort());
        telemetry.addData("Status", "Initialized - Press Play or Start from Web UI");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        AlphaTune tune = AlphaTune.getInstance();
        tune.onOpModeInitLoop();
        telemetry.addData("AlphaTune URL", "http://192.168.43.1:" + tune.getPort());
        telemetry.addData("Status", "Ready - Press Play or Start from Web UI");
        telemetry.update();
    }

    @Override
    public void start() {
        AlphaTune.getInstance().attachHardware(hardwareMap, true);
    }

    @Override
    public void loop() {
        AlphaTune tune = AlphaTune.getInstance();
        tune.onOpModeLoop();
        telemetry.addData("AlphaTune URL", "http://192.168.43.1:" + tune.getPort());
        telemetry.addData("Status", "Running");
        telemetry.addData("Motors Found", tune.getContext().getAvailableMotorNames().size());
        telemetry.update();
    }

    @Override
    public void stop() {
        AlphaTune.getInstance().detachHardware();
    }
}
