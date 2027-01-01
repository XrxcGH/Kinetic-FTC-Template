// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.KineticRoles;
import com.kinetic.KineticTunable;
import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;

import org.firstinspires.ftc.teamcode.hardware.Catalog;
import org.junit.BeforeClass;
import org.junit.Test;

import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;
import static org.junit.Assume.assumeTrue;

/**
 * RobotConstants: every tunable is public, static, and not final; every {@code @KineticTunable} passes the Kinetic
 * library's own validation (what {@code Kinetic.tunables} does when Robot calls it at INIT); every configuration name
 * in Hardware is unique; and the defaults are safe (mechanisms and vision off, setpoints inside their limits).
 */
public class RobotConstantsTest {
    private static final List<String> LOGS = Collections.synchronizedList(new ArrayList<String>());
    /** Registered field JSON by id, from the library's manifest. */
    private static final Map<String, Map<String, Object>> REGISTERED = new HashMap<String, Map<String, Object>>();

    /** Name patterns of geometry, gearing, limits, directions, and hardware choices: never changed while running. */
    private static final String[] NOT_WHILE_RUNNING = {"TICKS_PER", "GEAR_RATIO", "DIAMETER", "DIRECTION", "OFFSET",
            "MIN_", "MAX_", "ENABLED", "HAS_", "USE_", "REVERSED", "FACING", "HOME_", "HORIZONTAL", "PAR_", "PERP_",
            "CAMERA_", "TYPE", "BACKEND", "PRESSED_STATE", "MOTOR", "GAMEPAD"};
    /** Tunables that match a pattern above but may change while running (the frame-age filter and fusion switch). */
    private static final Set<String> WHILE_RUNNING_OK = new HashSet<String>(Arrays.asList("Vision.MAX_FRAME_AGE_MS",
            "Vision.FUSION_ENABLED"));

    /** Motors whose own encoder nothing reads: a dead-wheel encoder may share one of these names (its port's motor). */
    private static final Set<String> UNREAD_MOTORS = new HashSet<String>(Arrays.asList("FRONT_LEFT", "FRONT_RIGHT",
            "BACK_LEFT", "BACK_RIGHT", "LIFT_RIGHT", "FLYWHEEL_FOLLOWER", "INTAKE"));
    private static final Set<String> DEAD_WHEEL_NAMES = new HashSet<String>(Arrays.asList("PAR_LEFT", "PAR_RIGHT",
            "PERP"));

    @BeforeClass
    @SuppressWarnings("unchecked")
    public static void registerWithKinetic() {
        // a new core: the shared one keeps what an earlier test registered, with that test's values
        KineticCore core = new KineticCore();
        core.setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                LOGS.add(level + ": " + msg);
            }
        });
        core.tunables().register(RobotConstants.class);
        for (Object g : core.tunables().groupsJson()) {
            for (Object f : (List<Object>) ((Map<String, Object>) g).get("fields")) {
                Map<String, Object> m = (Map<String, Object>) f;
                REGISTERED.put((String) m.get("id"), m);
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** RobotConstants and every nested class, outer first (enums included; callers skip what they do not need). */
    private static List<Class<?>> allClasses() {
        List<Class<?>> out = new ArrayList<Class<?>>();
        addClass(RobotConstants.class, out);
        return out;
    }

    private static void addClass(Class<?> c, List<Class<?>> out) {
        out.add(c);
        for (Class<?> n : c.getDeclaredClasses()) addClass(n, out);
    }

    /** True when the class or an outer class is excluded from tuning. */
    private static boolean excluded(Class<?> c) {
        for (Class<?> k = c; k != null; k = k.getDeclaringClass()) {
            KineticTunable a = k.getAnnotation(KineticTunable.class);
            if (a != null && a.exclude()) return true;
        }
        return false;
    }

    /** The library's id for a field: the class chain from RobotConstants, then the field name. */
    private static String id(Field f) {
        String n = f.getDeclaringClass().getName();
        return n.substring(n.lastIndexOf('.') + 1).replace('$', '.') + "." + f.getName();
    }

    /** "Mechanisms.Lift.KP" for RobotConstants.Mechanisms.Lift.KP (the id without the outer class). */
    private static String shortId(Field f) {
        return id(f).substring("RobotConstants.".length());
    }

    /** Every field that should be tunable: annotated and not excluded, in a class that is not excluded. */
    private static List<Field> tunableFields() {
        List<Field> out = new ArrayList<Field>();
        for (Class<?> c : allClasses()) {
            if (c.isEnum() || excluded(c)) continue;
            for (Field f : c.getDeclaredFields()) {
                if (f.isSynthetic()) continue;
                KineticTunable a = f.getAnnotation(KineticTunable.class);
                if (a != null && !a.exclude()) out.add(f);
            }
        }
        return out;
    }

    private static boolean isNumber(Class<?> t) {
        return t == double.class || t == float.class || t == int.class || t == long.class || t == short.class
                || t == byte.class;
    }

    private static double num(Class<?> c, String name) throws Exception {
        return c.getField(name).getDouble(null);
    }

    private static Set<String> knownRoles() throws IllegalAccessException {
        Set<String> roles = new HashSet<String>();
        for (Field f : KineticRoles.class.getFields()) {
            boolean role = f.getType() == String.class && Modifier.isStatic(f.getModifiers());
            if (role && !f.getName().startsWith("META_")) {
                roles.add((String) f.get(null));
            }
        }
        return roles;
    }

    // ------------------------------------------------------------------------------------------------ tests

    @Test
    public void everyTunableIsPublicStaticAndNotFinal() {
        List<Field> fields = tunableFields();
        assertTrue("RobotConstants has tunables", fields.size() > 50);
        for (Field f : fields) {
            int m = f.getModifiers();
            assertTrue(id(f) + " is public", Modifier.isPublic(m));
            assertTrue(id(f) + " is static", Modifier.isStatic(m));
            assertFalse(id(f) + " is not final (javac would copy a final value into the code)", Modifier.isFinal(m));
        }
    }

    @Test
    public void everyPublicStaticFieldOfATunableClassIsAnnotated() {
        for (Class<?> c : allClasses()) {
            if (c.isEnum() || excluded(c)) continue;
            for (Field f : c.getDeclaredFields()) {
                int m = f.getModifiers();
                if (f.isSynthetic() || !Modifier.isStatic(m) || !Modifier.isPublic(m)) continue;
                assertNotNull(id(f) + " has @KineticTunable (label, units, and range for the app)",
                        f.getAnnotation(KineticTunable.class));
            }
        }
    }

    @Test
    public void everyAnnotationPassesTheLibraryValidation() {
        synchronized (LOGS) {
            for (String l : LOGS) {
                if ((l.startsWith("warn") || l.startsWith("error")) && l.contains("RobotConstants")) {
                    fail("Kinetic logged a problem with RobotConstants: " + l);
                }
            }
        }
        List<Field> fields = tunableFields();
        for (Field f : fields) {
            Map<String, Object> m = REGISTERED.get(id(f));
            assertNotNull(id(f) + " is registered by the library", m);
            assertEquals(id(f) + " is declared (its annotation is valid)", true, m.get("declared"));
            assertFalse(id(f) + " is not read-only", m.containsKey("readOnly"));
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            if (Double.isInfinite(a.min()) && Double.isInfinite(a.max())) continue;
            assertEquals(id(f) + " min", a.min(), (Double) m.get("min"), 0);
            assertEquals(id(f) + " max", a.max(), (Double) m.get("max"), 0);
        }
        int ours = 0;
        for (String id : REGISTERED.keySet()) if (id.startsWith("RobotConstants.")) ours++;
        assertEquals("Kinetic registers exactly the annotated fields", fields.size(), ours);
    }

    @Test
    public void everyAnnotationIsComplete() throws IllegalAccessException {
        Set<String> roles = knownRoles();
        for (Field f : tunableFields()) {
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            String id = id(f);
            assertFalse(id + " has a label", a.label().trim().isEmpty());
            assertFalse(id + " has a description", a.description().trim().isEmpty());
            assertTrue(id + " description is one sentence ending in a period", a.description().endsWith("."));
            if (!a.role().isEmpty()) {
                assertTrue(id + " role " + a.role() + " is a KineticRoles role", roles.contains(a.role()));
            }
            if (isNumber(f.getType())) {
                assertFalse(id + " has units", a.units().trim().isEmpty());
                assertFalse(id + " has a lower bound", Double.isInfinite(a.min()));
                assertFalse(id + " has an upper bound", Double.isInfinite(a.max()));
                assertTrue(id + " has a step", a.step() > 0);
            }
            boolean fixed = !WHILE_RUNNING_OK.contains(shortId(f));
            boolean matches = false;
            for (String p : NOT_WHILE_RUNNING) if (f.getName().contains(p)) matches = true;
            if (fixed && matches) {
                assertFalse(id + " (geometry, gearing, a limit, or hardware) cannot change while running",
                        a.whileRunning());
            }
        }
    }

    @Test
    public void everyHardwareNameIsUnique() throws IllegalAccessException {
        assertTrue("Hardware is not tunable", excluded(RobotConstants.Hardware.class));
        Map<String, String> names = new HashMap<String, String>();
        for (Field f : RobotConstants.Hardware.class.getDeclaredFields()) {
            if (f.isSynthetic()) continue;
            int m = f.getModifiers();
            assertTrue(id(f) + " is public static final",
                    Modifier.isPublic(m) && Modifier.isStatic(m) && Modifier.isFinal(m));
            assertEquals(id(f) + " is a String", String.class, f.getType());
            String name = (String) f.get(null);
            assertNotNull(id(f), name);
            assertFalse(id(f) + " is not empty", name.trim().isEmpty());
            assertEquals(id(f) + " has no leading or trailing spaces", name.trim(), name);
            for (Map.Entry<String, String> other : names.entrySet()) {
                assertTrue("Hardware." + f.getName() + " and Hardware." + other.getKey() + " both name \"" + name
                        + "\"", !name.equals(other.getValue()) || mayShareAName(f.getName(), other.getKey()));
            }
            names.put(f.getName(), name);
        }
        assertTrue("Hardware names every device", names.size() >= 20);
        // the template's own defaults are all different, shared ports included
        if (TemplateAssets.isUnsetTemplate()) {
            assertEquals("different names" + TemplateAssets.SET_NUMBER, names.size(),
                    new HashSet<String>(names.values()).size());
        }
    }

    /** The same pairs that INIT lets pass (HardwareValidation), so a team sees a wrong name before it deploys. */
    private static boolean mayShareAName(String a, String b) {
        // a dead-wheel encoder is read through a motor port, so it may share that motor's name
        return DEAD_WHEEL_NAMES.contains(a) && UNREAD_MOTORS.contains(b)
                || DEAD_WHEEL_NAMES.contains(b) && UNREAD_MOTORS.contains(a)
                // an intake with one servo gives both servo constants its name
                || a.startsWith("INTAKE_SERVO_") && b.startsWith("INTAKE_SERVO_");
    }

    @Test
    public void onlyADeadWheelOnAnUnreadPortOrASecondIntakeServoMayShareAName() {
        assertTrue(mayShareAName("PAR_LEFT", "FRONT_LEFT") && mayShareAName("INTAKE", "PERP"));
        assertTrue(mayShareAName("INTAKE_SERVO_LEFT", "INTAKE_SERVO_RIGHT"));
        for (String motor : new String[]{"LIFT_LEFT", "ARM", "FLYWHEEL", "TURRET"}) {
            assertFalse(motor, mayShareAName("PERP", motor) || mayShareAName(motor, "PERP"));
        }
        assertFalse("two dead wheels", mayShareAName("PAR_LEFT", "PERP"));
        assertFalse("a drive motor and a mechanism", mayShareAName("FRONT_LEFT", "INTAKE"));
    }

    @Test
    public void teamPlaceholdersAreStringsAndNotTunable() {
        assertTrue("Team is not tunable", excluded(RobotConstants.Team.class));
        assertTrue("team number is 1 to 5 digits", RobotConstants.Team.NUMBER.matches("[0-9]{1,5}"));
        assertFalse(RobotConstants.Team.NAME.trim().isEmpty());
        assertFalse(RobotConstants.Team.ROBOT_NAME.trim().isEmpty());
        for (String id : REGISTERED.keySet()) {
            assertFalse(id + " is not published", id.startsWith("RobotConstants.Team.")
                    || id.startsWith("RobotConstants.Hardware."));
        }
    }

    @Test
    public void choicesUseKnownIds() {
        assertTrue("Localizer.TYPE is a Drive Tuning localizer id, or auto: " + RobotConstants.Localizer.TYPE,
                Arrays.asList("auto", "pinpoint", "otos", "deadWheels3", "deadWheels2", "driveEncoders")
                        .contains(RobotConstants.Localizer.TYPE));
        assertTrue("Vision.BACKEND is limelight, webcam, or auto: " + RobotConstants.Vision.BACKEND,
                Arrays.asList("auto", "limelight", "webcam").contains(RobotConstants.Vision.BACKEND));
        assertTrue("Setup.DRIVE_MOTOR is a catalog id, sdk, or custom: " + RobotConstants.Setup.DRIVE_MOTOR,
                Catalog.motorSelectorIds().contains(RobotConstants.Setup.DRIVE_MOTOR));
        assertTrue("Setup.ODOMETRY_POD is a goBILDA pod or custom: " + RobotConstants.Setup.ODOMETRY_POD,
                Catalog.Pod.of(RobotConstants.Setup.ODOMETRY_POD) != null
                        || Catalog.CUSTOM.equals(RobotConstants.Setup.ODOMETRY_POD));
        assertTrue("Controls.OPERATOR_GAMEPAD is 1 or 2: " + RobotConstants.Controls.OPERATOR_GAMEPAD,
                RobotConstants.Controls.OPERATOR_GAMEPAD == 1 || RobotConstants.Controls.OPERATOR_GAMEPAD == 2);
        assertNotNull(RobotConstants.Field.ALLIANCE);
        assertNotNull(RobotConstants.Auto.DEFAULT_AUTO);
    }

    /** Fails after a typing mistake in DEFAULT_AUTO, or after an auto was renamed. */
    @Test
    public void theDefaultAutoIsInTheProject() {
        String auto = RobotConstants.Auto.DEFAULT_AUTO;
        boolean found = auto.isEmpty();
        // the exact name, like the robot: File.isFile() ignores capitals on Windows
        for (File f : TemplateAssets.assets("autos", ".kauto")) found |= f.getName().equals(auto + ".kauto");
        assertTrue("Auto.DEFAULT_AUTO is \"" + auto + "\", but there is no autos/" + auto + ".kauto", found);
    }

    @Test
    public void theSetupSelectorsShipTheTemplateDefaults() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        assertEquals("the template's example drive motor (reproduces Drive.TICKS_PER_REV 537.7)", "gobilda-5203-312",
                RobotConstants.Setup.DRIVE_MOTOR);
        assertEquals("the template's example pod (reproduces the pod ticks 19.894 per mm and 505.3 per in)",
                "gobilda-4bar", RobotConstants.Setup.ODOMETRY_POD);
        assertEquals("the operator is on gamepad 2", 2, RobotConstants.Controls.OPERATOR_GAMEPAD);
        Field gamepad = RobotConstants.Controls.class.getField("OPERATOR_GAMEPAD");
        assertEquals("OPERATOR_GAMEPAD is a whole gamepad number", int.class, gamepad.getType());
        KineticTunable a = gamepad.getAnnotation(KineticTunable.class);
        assertEquals(1, a.min(), 0);
        assertEquals(2, a.max(), 0);
        assertEquals(1, a.step(), 0);
        assertTrue("Setup is tunable", REGISTERED.containsKey("RobotConstants.Setup.DRIVE_MOTOR"));
        assertTrue(REGISTERED.containsKey("RobotConstants.Setup.ODOMETRY_POD"));
    }

    @Test
    public void driveBatteryAndGearingDefaults() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        assertEquals("GEAR_RATIO is motor turns per wheel turn; 1 is direct drive" + TemplateAssets.SET_NUMBER, 1.0,
                RobotConstants.Drive.GEAR_RATIO, 0);
        String gear = RobotConstants.Drive.class.getField("GEAR_RATIO").getAnnotation(KineticTunable.class)
                .description();
        assertTrue("GEAR_RATIO says motor turns per wheel turn: " + gear,
                gear.startsWith("Motor output turns per wheel turn"));
        assertTrue("BATTERY_FILTER is a share from 0 to 1",
                RobotConstants.Drive.BATTERY_FILTER > 0 && RobotConstants.Drive.BATTERY_FILTER <= 1);
        assertEquals("the drive filters as it did before the constant", 0.1, RobotConstants.Drive.BATTERY_FILTER, 0);
        assertEquals("the drive reads the battery every 5 loops, as Kinetic's tuners do", 5,
                RobotConstants.Drive.BATTERY_EVERY_LOOPS);
        assertEquals(int.class, RobotConstants.Drive.class.getField("BATTERY_EVERY_LOOPS").getType());
    }

    @Test
    public void otosOffsetsUseTheRobotFrame() throws Exception {
        String x = RobotConstants.Localizer.class.getField("OTOS_OFFSET_X_IN").getAnnotation(KineticTunable.class)
                .description();
        String y = RobotConstants.Localizer.class.getField("OTOS_OFFSET_Y_IN").getAnnotation(KineticTunable.class)
                .description();
        assertTrue("OTOS x is forward (the localizer and Drive Tuning frame): " + x, x.contains("forward"));
        assertTrue("OTOS y is left (the localizer and Drive Tuning frame): " + y, y.contains("left"));
    }

    @Test
    public void fusionOdometryTrustMatchesThePoseEstimatorDefaults() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        // KineticPoseEstimator.odometryStdDevs defaults to (1 in, 1 in, 0.05 rad)
        assertEquals(1.0, RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN, 0);
        assertEquals(Math.toDegrees(0.05), RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG, 0.001);
        assertTrue(REGISTERED.containsKey("RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN"));
        assertTrue(REGISTERED.containsKey("RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG"));
    }

    @Test
    public void webcamSizeIsASizeMostWebcamsSupport() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        // the VisionPortal's own default, which the SDK's built-in webcam calibrations cover
        assertEquals("webcam width" + TemplateAssets.SET_NUMBER, 640, RobotConstants.Vision.WEBCAM_WIDTH_PX);
        assertEquals("webcam height" + TemplateAssets.SET_NUMBER, 480, RobotConstants.Vision.WEBCAM_HEIGHT_PX);
        for (String name : new String[]{"WEBCAM_WIDTH_PX", "WEBCAM_HEIGHT_PX"}) {
            Field f = RobotConstants.Vision.class.getField(name);
            assertEquals(name + " is an int (the SDK's Size takes whole pixels)", int.class, f.getType());
            assertFalse(name + " is read when the camera starts", f.getAnnotation(KineticTunable.class).whileRunning());
            assertTrue(REGISTERED.containsKey("RobotConstants.Vision." + name));
        }
    }

    @Test
    public void mechanismsAndVisionAreOffByDefault() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        List<String> names = new ArrayList<String>();
        for (Class<?> c : RobotConstants.Mechanisms.class.getDeclaredClasses()) {
            names.add(c.getSimpleName());
            assertFalse(c.getSimpleName() + ".ENABLED is false by default" + TemplateAssets.SET_NUMBER,
                    c.getField("ENABLED").getBoolean(null));
        }
        Collections.sort(names);
        assertEquals(Arrays.asList("Arm", "Claw", "Flywheel", "Intake", "Lift", "Turret"), names);
        assertFalse("Vision.ENABLED is false by default" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.ENABLED);
        assertFalse("Vision.FUSION_ENABLED is false by default" + TemplateAssets.SET_NUMBER,
                RobotConstants.Vision.FUSION_ENABLED);
    }

    @Test
    public void setpointsAreInsideTheirLimits() throws Exception {
        checkSetpoints(RobotConstants.Mechanisms.Lift.class, "MIN_IN", "MAX_IN");
        checkSetpoints(RobotConstants.Mechanisms.Arm.class, "MIN_DEG", "MAX_DEG");
        checkSetpoints(RobotConstants.Mechanisms.Turret.class, "MIN_DEG", "MAX_DEG");
        checkSetpoints(RobotConstants.Mechanisms.Claw.class, "MIN_POSITION", "MAX_POSITION");
        Class<?> fly = RobotConstants.Mechanisms.Flywheel.class;
        assertTrue("Flywheel.SHOT_RPM must not be above Flywheel.MAX_RPM", num(fly, "SHOT_RPM") <= num(fly, "MAX_RPM"));
        assertTrue("Flywheel.IDLE_RPM must not be above Flywheel.SHOT_RPM", num(fly, "IDLE_RPM") <= num(fly, "SHOT_RPM"));
    }

    /** The other tests use the example numbers, so this one checks that the template ships with the same. */
    @Test
    public void theTemplateShipsTheExampleNumbers() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        ExampleConstants example = new ExampleConstants().install();
        try {
            assertEquals("shipped, example" + TemplateAssets.SET_NUMBER, new ArrayList<String>(), example.changed());
        } finally {
            example.restore();
        }
    }

    /** Some tests install the example twice. The team's values must still come back, or the tests here check the example. */
    @Test
    public void theTeamsValuesComeBackAfterTheExampleWasInstalledTwice() {
        double team = RobotConstants.Mechanisms.Lift.MAX_IN;
        ExampleConstants example = new ExampleConstants();
        try {
            RobotConstants.Mechanisms.Lift.MAX_IN = 31;
            example.install().install();
            example.restore();
            assertEquals(31, RobotConstants.Mechanisms.Lift.MAX_IN, 0);
        } finally {
            RobotConstants.Mechanisms.Lift.MAX_IN = team;
        }
    }

    private static void checkSetpoints(Class<?> c, String minName, String maxName) throws Exception {
        double min = num(c, minName), max = num(c, maxName);
        assertTrue(c.getSimpleName() + " " + minName + " < " + maxName, min < max);
        int n = 0;
        for (Field f : c.getDeclaredFields()) {
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            if (a == null || !KineticRoles.SETPOINT.equals(a.role())) continue;
            double v = f.getDouble(null);
            assertTrue(shortId(f) + " " + v + " is inside " + min + ".." + max, v >= min && v <= max);
            n++;
        }
        assertTrue(c.getSimpleName() + " has setpoints", n > 0);
    }
}
