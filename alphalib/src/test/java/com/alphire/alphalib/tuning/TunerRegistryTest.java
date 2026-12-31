package com.alphire.alphalib.tuning;

import com.alphire.alphalib.drive.config.MecanumConfig;
import com.alphire.alphalib.tuning.drivetrain.MecanumTuner;
import com.alphire.alphalib.tuning.procedure.Tuner;
import com.alphire.alphalib.tuning.procedure.TunerContext;
import com.alphire.alphalib.tuning.procedure.TunerProcedure;
import com.alphire.alphalib.tuning.procedure.TunerRegistry;
import com.google.gson.JsonObject;

import org.junit.Test;

import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

public class TunerRegistryTest {

    public static class SampleTuners {
        @Tuner(name = "Custom Mecanum")
        public static TunerProcedure overrideMecanum() {
            return new MecanumTuner(new MecanumConfig(c -> c.frontLeftName.set("fl_custom")));
        }

        @Tuner
        public static TunerProcedure dummyProcedure() {
            return new TunerProcedure() {
                @Override
                public String getId() {
                    return "dummy";
                }

                @Override
                public String getDisplayName() {
                    return "Dummy Procedure";
                }

                @Override
                public String getCategory() {
                    return "Localizer";
                }

                @Override
                public String getDescription() {
                    return "Test procedure";
                }

                @Override
                public JsonObject getState(TunerContext context) {
                    JsonObject obj = new JsonObject();
                    obj.addProperty("id", getId());
                    return obj;
                }

                @Override
                public JsonObject handleAction(String action, JsonObject payload, TunerContext context) {
                    return getState(context);
                }

                @Override
                public void loop(TunerContext context) {
                }

                @Override
                public void stop(TunerContext context) {
                }
            };
        }

        @Tuner
        public TunerProcedure nonStaticIgnored() {
            return null;
        }

        @Tuner
        public static TunerProcedure withArgIgnored(int x) {
            return null;
        }

        @Tuner
        public static String wrongReturnTypeIgnored() {
            return "nope";
        }
    }

    @Test
    public void defaultRegistryContainsAllSevenBuiltInTunersInOrder() {
        TunerRegistry registry = new TunerRegistry();
        List<TunerProcedure> all = registry.getAll();
        assertEquals(7, all.size());
        assertEquals("mecanum", all.get(0).getId());
        assertEquals("hdrive", all.get(1).getId());
        assertEquals("tank", all.get(2).getId());
        assertEquals("alphahybrid", all.get(3).getId());
        assertEquals("pid", all.get(4).getId());
        assertEquals("feedforward", all.get(5).getId());
        assertEquals("bangbang", all.get(6).getId());
    }

    @Test
    public void scanClassDiscoversValidTunerMethodsAndAppliesNameOverride() {
        TunerRegistry registry = new TunerRegistry();
        registry.scanClass(SampleTuners.class);

        assertTrue(registry.contains("dummy"));
        assertEquals("Custom Mecanum", registry.get("mecanum").getDisplayName());
        JsonObject state = registry.get("mecanum").getState(new TunerContext());
        assertEquals("Custom Mecanum", state.get("displayName").getAsString());
        assertEquals("fl_custom", state.getAsJsonObject("config").get("frontLeftName").getAsString());
        assertEquals(8, registry.getAll().size());
    }

    @Test
    public void isolatedRegistryStartsEmpty() {
        TunerRegistry registry = new TunerRegistry(false);
        assertFalse(registry.contains("mecanum"));
        assertNotNull(registry.getAll());
        assertEquals(0, registry.getAll().size());
    }
}
