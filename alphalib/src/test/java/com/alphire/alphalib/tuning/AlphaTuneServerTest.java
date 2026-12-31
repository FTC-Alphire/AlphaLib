package com.alphire.alphalib.tuning;

import com.alphire.alphalib.drive.FakeDcMotorEx;
import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.alphire.alphalib.tuning.procedure.TunerRegistry;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Map;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class AlphaTuneServerTest {

    private AlphaTune alphaTune;
    private FakeDcMotorEx fl;
    private FakeDcMotorEx fr;
    private FakeDcMotorEx bl;
    private FakeDcMotorEx br;
    private String baseUrl;

    @Before
    public void setUp() throws IOException {
        alphaTune = new AlphaTune(new TunerRegistry(), new TunerContext());
        fl = new FakeDcMotorEx();
        fr = new FakeDcMotorEx();
        bl = new FakeDcMotorEx();
        br = new FakeDcMotorEx();
        Map<String, DcMotorEx> devices = new HashMap<>();
        devices.put("frontLeft", fl.motor());
        devices.put("frontRight", fr.motor());
        devices.put("backLeft", bl.motor());
        devices.put("backRight", br.motor());
        alphaTune.attachHardware(DrivetrainTunerTest.createHardwareMap(devices), true);
        alphaTune.startServer(0);
        baseUrl = "http://127.0.0.1:" + alphaTune.getPort();
    }

    @After
    public void tearDown() {
        if (alphaTune != null) {
            alphaTune.emergencyStop();
            alphaTune.stopServer();
        }
    }

    @Test
    public void defaultPortIs26456() {
        assertEquals(26456, AlphaTune.DEFAULT_PORT);
    }

    @Test
    public void servesIndexHtmlAndStatusEndpoints() throws IOException {
        HttpResult index = request("GET", "/", null);
        assertEquals(200, index.code);
        assertTrue(index.contentType.contains("text/html"));
        assertTrue(index.body.contains("AlphaTune"));
        assertTrue(index.body.contains("26456"));

        HttpResult status = request("GET", "/api/status", null);
        assertEquals(200, status.code);
        JsonObject statusJson = new JsonParser().parse(status.body).getAsJsonObject();
        assertEquals(7, statusJson.getAsJsonArray("procedures").size());
        assertEquals(4, statusJson.getAsJsonArray("availableMotors").size());
        assertTrue(statusJson.has("availableCrServos"));
        assertTrue(statusJson.has("availableAnalogInputs"));
        assertTrue(statusJson.has("batteryVoltage"));
        assertTrue(statusJson.get("hardwareReady").getAsBoolean());
    }

    @Test
    public void executesProcedureActionsAndEmergencyStop() throws IOException {
        HttpResult stateRes = request("GET", "/api/procedures/mecanum/state", null);
        assertEquals(200, stateRes.code);
        JsonObject stateJson = new JsonParser().parse(stateRes.body).getAsJsonObject();
        assertTrue(stateJson.get("javaCode").getAsString().contains("new MecanumConfig"));

        HttpResult spinRes = request(
                "POST",
                "/api/procedures/mecanum/action",
                "{\"action\":\"spinMotor\",\"payload\":{\"slot\":\"frontLeft\",\"power\":0.35,\"durationMs\":1000}}"
        );
        assertEquals(200, spinRes.code);
        assertEquals(0.35, fl.power, 1e-9);

        HttpResult estopRes = request("POST", "/api/emergency-stop", "{}");
        assertEquals(200, estopRes.code);
        assertEquals(0.0, fl.power, 1e-9);
    }

    @Test
    public void returns404ForUnknownProcedureAnd409WhenDetached() throws IOException {
        HttpResult missing = request("GET", "/api/procedures/doesnotexist/state", null);
        assertEquals(404, missing.code);

        alphaTune.detachHardware();
        HttpResult conflict = request(
                "POST",
                "/api/procedures/mecanum/action",
                "{\"action\":\"spinMotor\",\"payload\":{\"slot\":\"frontLeft\"}}"
        );
        assertEquals(409, conflict.code);
    }

    @Test
    public void pidElevatorInchesStaysInTuningOverHttpAnd50HzLoop() throws Exception {
        request("POST", "/api/procedures/pid/action",
                "{\"action\":\"configure\",\"payload\":{\"mechanismType\":\"ELEVATOR\",\"unit\":\"INCHES\","
                        + "\"actuators\":[{\"actuatorKind\":\"DC_MOTOR\",\"name\":\"frontLeft\",\"direction\":\"FORWARD\",\"modelId\":\"gobilda_19_2\",\"motorToMechanismRatio\":1.0}]}}");
        request("POST", "/api/procedures/pid/action", "{\"action\":\"setZero\",\"payload\":{}}");
        fl.currentPosition = 0;
        request("POST", "/api/procedures/pid/action", "{\"action\":\"setLimit1\",\"payload\":{}}");
        fl.currentPosition = 200;
        request("POST", "/api/procedures/pid/action", "{\"action\":\"setLimit2\",\"payload\":{}}");
        request("POST", "/api/procedures/pid/action",
                "{\"action\":\"updateGains\",\"payload\":{\"kP\":0.2,\"target\":1.5}}");
        request("POST", "/api/procedures/pid/action",
                "{\"action\":\"startTuning\",\"payload\":{\"target\":1.5}}");

        for (int i = 0; i < 15; i++) {
            Thread.sleep(20);
            alphaTune.onOpModeLoop();
            fl.currentPosition += (int) Math.round(fl.power * 15.0);
        }

        HttpResult st = request("GET", "/api/procedures/pid/state", null);
        JsonObject live = new JsonParser().parse(st.body).getAsJsonObject().getAsJsonObject("live");
        assertEquals("tuning", live.get("activeMode").getAsString());
        assertEquals("PID", live.get("phase").getAsString());
        assertTrue(new JsonParser().parse(st.body).getAsJsonObject().getAsJsonArray("telemetryHistory").size() >= 5);
    }

    private HttpResult request(String method, String path, String jsonBody) throws IOException {
        URL url = new URL(baseUrl + path);
        HttpURLConnection conn = (HttpURLConnection) url.openConnection();
        conn.setRequestMethod(method);
        conn.setConnectTimeout(3000);
        conn.setReadTimeout(3000);
        if (jsonBody != null) {
            conn.setDoOutput(true);
            conn.setRequestProperty("Content-Type", "application/json; charset=utf-8");
            try (OutputStream out = conn.getOutputStream()) {
                out.write(jsonBody.getBytes(StandardCharsets.UTF_8));
            }
        }
        int code = conn.getResponseCode();
        InputStream in = code >= 400 ? conn.getErrorStream() : conn.getInputStream();
        String body = in != null ? readAll(in) : "";
        String contentType = conn.getContentType() != null ? conn.getContentType() : "";
        conn.disconnect();
        return new HttpResult(code, contentType, body);
    }

    private static String readAll(InputStream in) throws IOException {
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buf = new byte[4096];
            int n;
            while ((n = in.read(buf)) != -1) {
                out.write(buf, 0, n);
            }
            return new String(out.toByteArray(), StandardCharsets.UTF_8);
        } finally {
            in.close();
        }
    }

    private static final class HttpResult {
        final int code;
        final String contentType;
        final String body;

        HttpResult(int code, String contentType, String body) {
            this.code = code;
            this.contentType = contentType;
            this.body = body;
        }
    }
}
