package com.alphire.alphalib.tuning.server;

import com.alphire.alphalib.tuning.AlphaTune;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.google.gson.JsonSyntaxException;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Map;

import fi.iki.elonen.NanoHTTPD;

/**
 * Embedded {@link NanoHTTPD} web server serving the offline AlphaTune interface and JSON REST API
 * (default port {@link AlphaTune#DEFAULT_PORT}, {@code 26456}).
 */
public class AlphaTuneServer extends NanoHTTPD {

    private static final String INDEX_RESOURCE = "/alphatune/index.html";
    private static final String MIME_JSON = "application/json; charset=utf-8";
    private static final String MIME_HTML = "text/html; charset=utf-8";

    private final AlphaTune controller;
    private final String cachedIndexHtml;

    /**
     * Creates a new AlphaTune HTTP server bound to {@code port}.
     *
     * @param port       TCP port (use {@code 0} for an ephemeral port in tests)
     * @param controller owning AlphaTune controller
     */
    public AlphaTuneServer(int port, AlphaTune controller) {
        super(port);
        this.controller = controller;
        this.cachedIndexHtml = loadIndexHtml();
    }

    /**
     * Starts the HTTP server on a daemon thread so it never blocks Robot Controller shutdown.
     *
     * @throws IOException if binding the port fails
     */
    public void startDaemon() throws IOException {
        start(NanoHTTPD.SOCKET_READ_TIMEOUT, true);
    }

    @Override
    public Response serve(IHTTPSession session) {
        Method method = session.getMethod();
        String uri = session.getUri();
        if (uri == null) {
            uri = "/";
        }

        if (Method.OPTIONS.equals(method)) {
            return withCors(newFixedLengthResponse(Response.Status.NO_CONTENT, "text/plain", ""));
        }

        try {
            if (Method.GET.equals(method) && ("/".equals(uri) || "/index.html".equals(uri))) {
                return withCors(newFixedLengthResponse(Response.Status.OK, MIME_HTML, cachedIndexHtml));
            }
            if (Method.GET.equals(method) && "/api/status".equals(uri)) {
                return jsonOk(controller.getStatusJson());
            }
            if (Method.POST.equals(method) && "/api/opmode/start".equals(uri)) {
                consumeBody(session);
                controller.startTuningOpMode();
                return jsonOk(controller.getStatusJson());
            }
            if (Method.POST.equals(method) && "/api/opmode/stop".equals(uri)) {
                consumeBody(session);
                controller.stopTuningOpMode();
                return jsonOk(controller.getStatusJson());
            }
            if (Method.POST.equals(method) && "/api/emergency-stop".equals(uri)) {
                consumeBody(session);
                controller.emergencyStop();
                return jsonOk(controller.getStatusJson());
            }

            if (uri.startsWith("/api/procedures/")) {
                String remainder = uri.substring("/api/procedures/".length());
                String[] parts = remainder.split("/");
                if (parts.length == 2 && !parts[0].trim().isEmpty()) {
                    String procedureId = parts[0].trim();
                    String endpoint = parts[1].trim();
                    if (Method.GET.equals(method) && "state".equals(endpoint)) {
                        JsonObject state = controller.getProcedureState(procedureId);
                        if (state == null) {
                            return jsonError(Response.Status.NOT_FOUND, "Unknown procedure: " + procedureId);
                        }
                        return jsonOk(state);
                    }
                    if (Method.POST.equals(method) && "action".equals(endpoint)) {
                        JsonObject body = parseJsonBody(session);
                        if (!body.has("action") || body.get("action").isJsonNull()) {
                            return jsonError(Response.Status.BAD_REQUEST, "Missing required 'action' field");
                        }
                        String action = body.get("action").getAsString();
                        JsonObject payload = new JsonObject();
                        if (body.has("payload") && body.get("payload").isJsonObject()) {
                            payload = body.getAsJsonObject("payload");
                        }
                        JsonObject state = controller.handleAction(procedureId, action, payload);
                        if (state == null) {
                            return jsonError(Response.Status.NOT_FOUND, "Unknown procedure: " + procedureId);
                        }
                        return jsonOk(state);
                    }
                }
            }

            return jsonError(Response.Status.NOT_FOUND, "Not found: " + method + " " + uri);
        } catch (IllegalArgumentException | JsonSyntaxException e) {
            return jsonError(Response.Status.BAD_REQUEST, e.getMessage());
        } catch (IllegalStateException e) {
            return jsonError(Response.Status.CONFLICT, e.getMessage());
        } catch (Exception e) {
            return jsonError(Response.Status.INTERNAL_ERROR,
                    e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName());
        }
    }

    private JsonObject parseJsonBody(IHTTPSession session) throws IOException, ResponseException {
        String raw = consumeBody(session);
        if (raw == null || raw.trim().isEmpty()) {
            return new JsonObject();
        }
        @SuppressWarnings("deprecation")
        JsonElement parsed = new JsonParser().parse(raw);
        if (!parsed.isJsonObject()) {
            throw new IllegalArgumentException("Request body must be a JSON object");
        }
        return parsed.getAsJsonObject();
    }

    private String consumeBody(IHTTPSession session) throws IOException, ResponseException {
        Map<String, String> files = new HashMap<>();
        session.parseBody(files);
        String postData = files.get("postData");
        return postData != null ? postData : "";
    }

    private Response jsonOk(JsonObject obj) {
        return withCors(newFixedLengthResponse(Response.Status.OK, MIME_JSON, obj.toString()));
    }

    private Response jsonError(Response.Status status, String message) {
        JsonObject err = new JsonObject();
        err.addProperty("error", message != null ? message : status.getDescription());
        return withCors(newFixedLengthResponse(status, MIME_JSON, err.toString()));
    }

    private Response withCors(Response response) {
        response.addHeader("Access-Control-Allow-Origin", "*");
        response.addHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
        response.addHeader("Access-Control-Allow-Headers", "Content-Type");
        response.addHeader("Cache-Control", "no-store");
        return response;
    }

    private static String loadIndexHtml() {
        InputStream in = AlphaTuneServer.class.getResourceAsStream(INDEX_RESOURCE);
        if (in == null) {
            return "<!DOCTYPE html><html><head><title>AlphaTune</title></head>"
                    + "<body><h1>AlphaTune</h1><p>UI resource missing: " + INDEX_RESOURCE + "</p></body></html>";
        }
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buffer = new byte[4096];
            int read;
            while ((read = in.read(buffer)) != -1) {
                out.write(buffer, 0, read);
            }
            return new String(out.toByteArray(), StandardCharsets.UTF_8);
        } catch (IOException e) {
            return "<!DOCTYPE html><html><head><title>AlphaTune</title></head>"
                    + "<body><h1>AlphaTune</h1><p>Failed to load UI resource.</p></body></html>";
        } finally {
            try {
                in.close();
            } catch (IOException ignored) {
                // Ignore close error.
            }
        }
    }
}
