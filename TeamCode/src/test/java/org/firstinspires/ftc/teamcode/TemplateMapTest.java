// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.KineticTunable;
import com.kinetic.auto.KineticRobotConfig;

import org.firstinspires.ftc.teamcode.hardware.Catalog;
import org.firstinspires.ftc.teamcode.hardware.HardwareSelection;
import org.firstinspires.ftc.teamcode.hardware.Inventory;
import org.junit.BeforeClass;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;
import static org.junit.Assume.assumeTrue;

/**
 * kinetic.template.json, the target map Kinetic reads to know where every value lives, agrees with the code:
 * <ul>
 *   <li>every target's file exists; a Java target's class chain resolves by reflection, its member is a public, static,
 *       non-final field whose type matches valueKind, and its runtime path names that field;</li>
 *   <li>every projectJson target's JSON path exists in kinetic.project.json;</li>
 *   <li>every RobotConstants tunable Kinetic can write has a target, and the labels and ranges match its
 *       {@code @KineticTunable};</li>
 *   <li>every hardware value is a RobotConstants.Hardware name, and every Hardware name is listed;</li>
 *   <li>every placeholder token occurs once in its file (as a whole token, the way New project replaces it);</li>
 *   <li>the shipped camera rows agree with the Camera point of interest in robot/robot3d.json.</li>
 * </ul>
 * Files are parsed with the Kinetic library's own JSON reader (com.kinetic.auto.AutoJson). The checks of the template
 * as shipped (the map covers every tunable and device, the placeholders are in place, and the example POIs) are
 * skipped once New project has set a team number ({@link TemplateAssets#isUnsetTemplate()}); the agreement checks
 * keep running in a team's project, in any package.
 */
public class TemplateMapTest {
    /** The robot code's package (New project may move it; the map's files and runtime paths move with it). */
    private static final String PACKAGE = RobotConstants.class.getPackage().getName();
    private static final String JAVA_ROOT = "TeamCode/src/main/java/";
    private static final String PROJECT_FILE = "kinetic.project.json";
    private static final double EPS = 1e-9;
    /**
     * Targets in the shipped map. A new tunable in RobotConstants needs a target too, so this number then goes up.
     */
    private static final int SHIPPED_TARGETS = 189;

    private static final Set<String> APPLIES = new HashSet<String>(Arrays.asList("immediate", "nextInit", "rebuild",
            "deploy"));
    private static final Set<String> VALUE_KINDS = new HashSet<String>(Arrays.asList("number", "enum", "boolean",
            "class"));
    /** Drive Tuning's localizer ids (DriveLocalizerKind in Kinetic's protocol.ts). */
    private static final Set<String> LOCALIZERS = new HashSet<String>(Arrays.asList("driveEncoders", "deadWheels2",
            "deadWheels3", "pinpoint", "otos", "octoquad", "teamFactory"));
    /** The drivetrains this robot code can drive (Backends): New project and the starter kits pick one. */
    private static final Set<String> DRIVETRAINS = new HashSet<String>(Arrays.asList("mecanum", "xdrive", "tank"));
    private static final Set<String> MEANINGS = new HashSet<String>(Arrays.asList("teamNumber", "teamName",
            "robotName"));
    /**
     * RobotConstants tunables the map leaves out on purpose: Auto.DEFAULT_AUTO is free text (an auto's name), which no
     * valueKind holds.
     */
    private static final Set<String> NOT_IN_MAP = new HashSet<String>(Arrays.asList("Auto.DEFAULT_AUTO"));

    private static Map<String, Object> manifest;
    private static List<Map<String, Object>> targets;
    private static Map<String, Object> project;
    private static Map<String, Object> robot3d;

    @BeforeClass
    public static void readFiles() {
        manifest = TemplateAssets.json("kinetic.template.json");
        targets = new ArrayList<Map<String, Object>>();
        for (Object t : TemplateAssets.list(manifest.get("targets"))) targets.add(TemplateAssets.obj(t));
        project = TemplateAssets.json(PROJECT_FILE);
        robot3d = TemplateAssets.json("robot/robot3d.json");
    }

    // ------------------------------------------------------------------------------------------------ the file

    @Test
    public void theManifestHasTheTemplateFormat() {
        assertEquals("kinetic.template/1", manifest.get("format"));
        Map<String, Object> template = TemplateAssets.obj(manifest.get("template"));
        for (String key : new String[]{"name", "version", "kineticVersion"}) {
            Object v = template.get(key);
            assertTrue("template." + key + " is a nonempty string", v instanceof String && !((String) v).isEmpty());
        }
        assertFalse("the map lists targets", targets.isEmpty());
    }

    @Test
    public void everyTargetHasTheRequiredFieldsAndAUniqueId() {
        Set<String> ids = new HashSet<String>();
        for (Map<String, Object> t : targets) {
            String id = str(t, "id");
            assertTrue("duplicate id " + id, ids.add(id));
            String file = str(t, "file");
            assertFalse(id + ": the file stays inside the project", file.startsWith("/") || file.contains("..")
                    || file.contains("\\") || file.matches("^[A-Za-z]:.*"));
            assertFalse(id + ": classChain is a list of names", TemplateAssets.list(t.get("classChain")).isEmpty());
            for (Object c : TemplateAssets.list(t.get("classChain"))) {
                assertTrue(id + ": classChain names", c instanceof String && !((String) c).isEmpty());
            }
            str(t, "member");
            str(t, "shape");
            assertTrue(id + ": units is a string", t.get("units") instanceof String);
            assertTrue(id + ": applies", APPLIES.contains(t.get("applies")));
            Object kind = t.get("valueKind");
            assertTrue(id + ": valueKind", kind == null || VALUE_KINDS.contains(kind));
            // A measured value names its result; a typed one (the mass) may name a result with no test.
            if (t.get("measuredBy") != null) assertTrue(id + ": measuredBy needs a result", t.get("result") != null);
            if (t.get("valid") != null) {
                Map<String, Object> valid = TemplateAssets.obj(t.get("valid"));
                if (valid.get("min") != null && valid.get("max") != null) {
                    assertTrue(id + ": valid.min <= valid.max", num(valid.get("min")) <= num(valid.get("max")));
                }
            }
            if (t.get("when") != null) {
                Map<String, Object> when = TemplateAssets.obj(t.get("when"));
                if (when.get("localizer") != null) {
                    for (Object l : TemplateAssets.list(when.get("localizer"))) {
                        assertTrue(id + ": localizer id " + l, LOCALIZERS.contains(l));
                    }
                }
                if (when.get("drive") != null) {
                    for (Object d : TemplateAssets.list(when.get("drive"))) {
                        assertTrue(id + ": drivetrain id " + d,
                                Arrays.asList(KineticRobotConfig.DRIVETRAINS).contains(d));
                    }
                }
            }
        }
    }

    @Test
    public void theShippedMapHasEveryTarget() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        assertEquals(SHIPPED_TARGETS, targets.size());
    }

    /** Setup.DRIVE_MOTOR's enumValues copy Kinetic's catalog ids, then sdk and custom; it shows always. */
    @Test
    public void theDriveMotorTargetListsTheCatalogIds() {
        Map<String, Object> t = target("Setup.DRIVE_MOTOR");
        assertEquals("enum", t.get("valueKind"));
        assertEquals(Catalog.motorSelectorIds(), strings(t.get("enumValues")));
        assertEquals("Setup", t.get("group"));
        assertNull("every drive needs a motor, so no when condition", t.get("when"));
    }

    /**
     * The drive motor directions show for every drivetrain the template drives (mecanum, X-drive, and tank); the strafe
     * multiplier only for the two that strafe.
     */
    @Test
    public void theDriveConditionsNameEveryDrivetrainThatUsesTheTarget() {
        for (String wheel : new String[]{"FRONT_LEFT", "FRONT_RIGHT", "BACK_LEFT", "BACK_RIGHT"}) {
            Map<String, Object> t = target("Drive." + wheel + "_DIRECTION");
            assertEquals(wheel, Arrays.asList("mecanum", "xdrive", "tank"),
                    strings(TemplateAssets.obj(t.get("when")).get("drive")));
        }
        Map<String, Object> strafe = target("robot.strafeMultiplier");
        assertEquals(Arrays.asList("mecanum", "xdrive"), strings(TemplateAssets.obj(strafe.get("when")).get("drive")));
    }

    /**
     * Setup.ODOMETRY_POD lists the SDK's two goBILDA pods, then custom; it is a selector a team must choose (check
     * "set") and shows for the localizers that use a pod.
     */
    @Test
    public void theOdometryPodTargetListsTheSdkPods() {
        Map<String, Object> t = target("Setup.ODOMETRY_POD");
        assertEquals("enum", t.get("valueKind"));
        List<String> ids = new ArrayList<String>();
        for (Catalog.Pod p : Catalog.Pod.values()) ids.add(p.id);
        ids.add(Catalog.CUSTOM);
        assertEquals(ids, strings(t.get("enumValues")));
        assertEquals("Setup", t.get("group"));
        assertEquals("set", t.get("check"));
        assertEquals("nextInit", t.get("applies"));
        assertEquals(Arrays.asList("pinpoint", "deadWheels3", "deadWheels2"),
                strings(TemplateAssets.obj(t.get("when")).get("localizer")));
    }

    /** The app offers every localizer and camera id that the code accepts, and no other. */
    @Test
    public void theLocalizerAndCameraTargetsListWhatTheCodeAccepts() {
        HardwareSelection s = HardwareSelection.resolve(HardwareSelection.Inputs.fromConstants(null), Inventory.empty());
        List<String> localizers = strings(target("Localizer.TYPE").get("enumValues"));
        List<String> cameras = strings(target("Vision.BACKEND").get("enumValues"));
        assertEquals(new HashSet<String>(s.odometry().validIds), new HashSet<String>(localizers));
        assertEquals("no id twice", s.odometry().validIds.size(), localizers.size());
        assertEquals(new HashSet<String>(s.vision().validIds), new HashSet<String>(cameras));
        assertEquals("no id twice", s.vision().validIds.size(), cameras.size());
    }

    /** The drive and odometry ticks fields take 0, which means "derive". */
    @Test
    public void theDerivableDriveAndOdometryTicksAllowZero() {
        for (String id : new String[]{"Drive.TICKS_PER_REV", "Localizer.PINPOINT_POD_TICKS_PER_MM",
                "Localizer.DEAD_WHEEL_TICKS_PER_IN"}) {
            Map<String, Object> valid = TemplateAssets.obj(target(id).get("valid"));
            assertEquals(id + ": valid.min", 0, num(valid.get("min")), 0);
        }
    }

    /** Controls.OPERATOR_GAMEPAD is a gamepad number, 1 or 2. */
    @Test
    public void theOperatorGamepadTargetIsOneOrTwo() {
        Map<String, Object> t = target("Controls.OPERATOR_GAMEPAD");
        assertEquals("number", t.get("valueKind"));
        Map<String, Object> valid = TemplateAssets.obj(t.get("valid"));
        assertEquals(1, num(valid.get("min")), 0);
        assertEquals(2, num(valid.get("max")), 0);
        assertEquals("nextInit", t.get("applies"));
    }

    private static Map<String, Object> target(String id) {
        for (Map<String, Object> t : targets) {
            if (id.equals(t.get("id"))) return t;
        }
        fail("the map has no target " + id);
        return null;
    }

    // ------------------------------------------------------------------------------------------------ Java targets

    @Test
    public void everyJavaTargetResolvesToATunableStaticField() throws Exception {
        int java = 0;
        for (Map<String, Object> t : targets) {
            if (PROJECT_FILE.equals(t.get("file"))) continue;
            java++;
            String id = str(t, "id");
            String file = str(t, "file");
            assertTrue(id + ": the file exists: " + file, TemplateAssets.file(file).isFile());
            assertEquals(id + ": shape", "staticField", t.get("shape"));
            List<Object> chain = TemplateAssets.list(t.get("classChain"));
            assertEquals(id + ": the file is the outer class's", JAVA_ROOT + PACKAGE.replace('.', '/') + "/"
                    + chain.get(0) + ".java", file);

            Class<?> c = Class.forName(PACKAGE + "." + chain.get(0));
            for (int i = 1; i < chain.size(); i++) c = nested(c, (String) chain.get(i), id);
            Field f = c.getDeclaredField(str(t, "member"));
            int mod = f.getModifiers();
            assertTrue(id + " is public", Modifier.isPublic(mod));
            assertTrue(id + " is static", Modifier.isStatic(mod));
            assertFalse(id + " is not final (javac would copy a final value into the code)", Modifier.isFinal(mod));
            assertTypeMatches(t, f);

            StringBuilder path = new StringBuilder(PACKAGE);
            for (Object name : chain) path.append('.').append(name);
            path.append('.').append(f.getName());
            Map<String, Object> runtime = TemplateAssets.obj(t.get("runtime"));
            assertEquals(id + ": runtime path", path.toString(), runtime.get("path"));
            assertEquals(id + ": runtime kind", "staticField", runtime.get("kind"));

            KineticTunable k = f.getAnnotation(KineticTunable.class);
            assertNotNull(id + " has @KineticTunable", k);
            assertEquals(id + ": label", k.label(), t.get("label"));
            assertEquals(id + ": units", k.units(), t.get("units"));
            assertEquals(id + ": applies follows whileRunning", k.whileRunning() ? "immediate" : "nextInit",
                    t.get("applies"));
            if (t.get("valid") != null) {
                Map<String, Object> valid = TemplateAssets.obj(t.get("valid"));
                if (valid.get("min") != null) assertEquals(id + ": valid.min", k.min(), num(valid.get("min")), EPS);
                if (valid.get("max") != null) assertEquals(id + ": valid.max", k.max(), num(valid.get("max")), EPS);
            }
        }
        assertTrue("the map has RobotConstants targets", java > 0);
    }

    private static Class<?> nested(Class<?> outer, String name, String id) {
        for (Class<?> c : outer.getDeclaredClasses()) {
            if (c.getSimpleName().equals(name)) return c;
        }
        fail(id + ": " + outer.getSimpleName() + " has no nested class " + name);
        return null;
    }

    /** The field's type matches valueKind (and enumType and enumValues), and its default passes the target's checks. */
    private static void assertTypeMatches(Map<String, Object> t, Field f) throws IllegalAccessException {
        String id = str(t, "id");
        String kind = t.get("valueKind") == null ? "number" : (String) t.get("valueKind");
        Class<?> type = f.getType();
        Object value = f.get(null);
        if ("number".equals(kind)) {
            assertTrue(id + ": a number field (" + type + ")", type == double.class || type == int.class
                    || type == float.class || type == long.class);
            assertNull(id, t.get("enumValues"));
            if (t.get("valid") != null) {
                Map<String, Object> valid = TemplateAssets.obj(t.get("valid"));
                double v = ((Number) value).doubleValue();
                if (valid.get("min") != null) {
                    assertTrue(id + ": the default is at least valid.min", v >= num(valid.get("min")));
                }
                if (valid.get("max") != null) {
                    assertTrue(id + ": the default is at most valid.max", v <= num(valid.get("max")));
                }
            }
        } else if ("boolean".equals(kind)) {
            assertEquals(id + ": a boolean field", boolean.class, type);
        } else if ("enum".equals(kind)) {
            List<String> values = strings(t.get("enumValues"));
            assertFalse(id + ": enumValues", values.isEmpty());
            if (type.isEnum()) {
                List<String> constants = new ArrayList<String>();
                for (Object e : type.getEnumConstants()) constants.add(((Enum<?>) e).name());
                assertEquals(id + ": enumValues are the enum's constants", constants, values);
                String enumType = str(t, "enumType");
                assertTrue(id + ": enumType " + enumType + " names " + type.getName(),
                        type.getName().replace('$', '.').endsWith("." + enumType));
            } else {
                assertEquals(id + ": an enum target is an enum field or a String with a fixed list", String.class,
                        type);
                assertNull(id + ": a String field has no enumType", t.get("enumType"));
            }
            assertTrue(id + ": the default " + value + " is one of enumValues", values.contains(
                    value instanceof Enum ? ((Enum<?>) value).name() : String.valueOf(value)));
        } else {
            fail(id + ": valueKind " + kind + " is not used for RobotConstants");
        }
    }

    /** The shipped map covers every tunable (a team's own new tunables need no target to be tuned live). */
    @Test
    public void everyWritableRobotConstantsTunableHasATarget() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Set<String> mapped = new HashSet<String>();
        for (Map<String, Object> t : targets) {
            if (PROJECT_FILE.equals(t.get("file"))) continue;
            List<Object> chain = TemplateAssets.list(t.get("classChain"));
            StringBuilder key = new StringBuilder();
            for (int i = 1; i < chain.size(); i++) key.append(chain.get(i)).append('.');
            mapped.add(key + str(t, "member"));
        }
        List<String> missing = new ArrayList<String>();
        collectTunables(RobotConstants.class, "", missing, mapped);
        assertTrue("RobotConstants tunables with no target: " + missing, missing.isEmpty());
        for (String left : NOT_IN_MAP) assertFalse(left + " is left out on purpose", mapped.contains(left));
    }

    private static void collectTunables(Class<?> c, String prefix, List<String> missing, Set<String> mapped) {
        for (Field f : c.getDeclaredFields()) {
            int mod = f.getModifiers();
            boolean tunable = f.getAnnotation(KineticTunable.class) != null;
            if (!Modifier.isStatic(mod) || Modifier.isFinal(mod) || !tunable) continue;
            String key = prefix + f.getName();
            if (!mapped.contains(key) && !NOT_IN_MAP.contains(key)) missing.add(key);
        }
        for (Class<?> inner : c.getDeclaredClasses()) {
            if (inner.isEnum()) continue;
            KineticTunable k = inner.getAnnotation(KineticTunable.class);
            if (k != null && k.exclude()) continue;
            collectTunables(inner, prefix + inner.getSimpleName() + ".", missing, mapped);
        }
    }

    @Test
    public void mechanismAndPoiTagsMatchTheirClasses() {
        for (Map<String, Object> t : targets) {
            if (PROJECT_FILE.equals(t.get("file"))) continue;
            String id = str(t, "id");
            List<Object> chain = TemplateAssets.list(t.get("classChain"));
            boolean mechanism = chain.size() == 3 && "Mechanisms".equals(chain.get(1));
            assertEquals(id + ": mechanism", mechanism ? chain.get(2) : null, t.get("mechanism"));
            assertEquals(id + ": group", chain.get(1), t.get("group"));
            if (t.get("poi") != null) {
                assertEquals(id + ": camera rows are in Vision", "Vision", chain.get(1));
                assertNotNull(id + ": robot3d.json has the POI " + t.get("poi"), poi((String) t.get("poi")));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ project targets

    @Test
    public void everyProjectTargetPathExistsInTheProjectFile() {
        int count = 0;
        for (Map<String, Object> t : targets) {
            if (!PROJECT_FILE.equals(t.get("file"))) continue;
            count++;
            String id = str(t, "id");
            assertEquals(id + ": shape", "projectJson", t.get("shape"));
            Map<String, Object> at = project;
            StringBuilder path = new StringBuilder();
            for (Object key : TemplateAssets.list(t.get("classChain"))) {
                path.append(key).append('.');
                assertTrue(id + ": " + path + " exists in " + PROJECT_FILE, at.containsKey(key));
                at = TemplateAssets.obj(at.get(key));
            }
            assertTrue(id + ": " + path + t.get("member") + " exists in " + PROJECT_FILE,
                    at.containsKey(str(t, "member")));
            StringBuilder dotted = new StringBuilder();
            for (Object key : TemplateAssets.list(t.get("classChain"))) dotted.append(key).append('.');
            assertEquals(id + ": the id is the JSON path (Drive Tuning's Kinetic profile ids)",
                    dotted + str(t, "member"), id);
        }
        assertTrue("the map has the follower gains and the robot values", count >= 9);
    }

    @Test
    public void theProjectHasADrivetrainTheCodeCanDrive() {
        Object drivetrain = TemplateAssets.obj(project.get("robot")).get("drivetrain");
        assertTrue("robot.drivetrain " + drivetrain + " is one of " + DRIVETRAINS, DRIVETRAINS.contains(drivetrain));
    }

    /** In a team's project, INIT warns when these two do not agree (HardwareValidation). */
    @Test
    public void theProjectAndRobotConstantsAgreeOnTheDrive() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Map<String, Object> robot = TemplateAssets.obj(project.get("robot"));
        assertEquals("wheel diameter" + TemplateAssets.SET_NUMBER, RobotConstants.Drive.WHEEL_DIAMETER_IN,
                num(robot.get("wheelDiameterIn")), EPS);
        Map<String, Object> motor = TemplateAssets.obj(robot.get("motor"));
        assertEquals("gear ratio" + TemplateAssets.SET_NUMBER, RobotConstants.Drive.GEAR_RATIO,
                num(motor.get("gearRatio")), EPS);
    }

    // ------------------------------------------------------------------------------------------------ hardware

    @Test
    public void everyHardwareValueIsARobotConstantsHardwareName() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Map<String, String> names = hardwareNames();
        Map<String, Object> hardware = TemplateAssets.obj(manifest.get("hardware"));
        for (Map.Entry<String, Object> e : hardware.entrySet()) {
            assertTrue("hardware." + e.getKey() + " = " + e.getValue() + " is a RobotConstants.Hardware name"
                    + TemplateAssets.SET_NUMBER,
                    names.containsValue(e.getValue()));
        }
    }

    /** The shipped map lists every device (a team's own new devices need no role). */
    @Test
    public void everyHardwareNameIsInTheMap() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Map<String, Object> hardware = TemplateAssets.obj(manifest.get("hardware"));
        Set<String> listed = new HashSet<String>();
        for (Object v : hardware.values()) listed.add((String) v);
        for (Map.Entry<String, String> e : hardwareNames().entrySet()) {
            assertTrue("RobotConstants.Hardware." + e.getKey() + " is in the hardware map" + TemplateAssets.SET_NUMBER,
                    listed.contains(e.getValue()));
        }
        for (String role : new String[]{"frontLeft", "frontRight", "backLeft", "backRight", "imu", "pinpoint", "otos",
                "parLeft", "parRight", "perp", "limelight", "webcam"}) {
            assertTrue("hardware has the role " + role, hardware.containsKey(role));
        }
    }

    // ------------------------------------------------------------------------------------------------ placeholders

    @Test
    public void everyPlaceholderHasAKnownMeaningAndAFile() {
        List<Object> placeholders = TemplateAssets.list(manifest.get("placeholders"));
        Set<String> meanings = new HashSet<String>();
        for (Object o : placeholders) {
            Map<String, Object> p = TemplateAssets.obj(o);
            String file = str(p, "file");
            String token = str(p, "token");
            String meaning = str(p, "meaning");
            assertTrue("meaning " + meaning, MEANINGS.contains(meaning));
            assertTrue("one token per meaning: " + meaning, meanings.add(meaning));
            assertTrue("the placeholder file exists: " + file, TemplateAssets.file(file).isFile());
            assertTrue(token + " is quoted, so only the string literal changes", token.length() > 2
                    && token.startsWith("\"") && token.endsWith("\""));
        }
        assertEquals("a token for every meaning", MEANINGS, meanings);
    }

    /** New project finds each token exactly once, so it changes the one constant and nothing else. */
    @Test
    public void everyPlaceholderTokenOccursOnceInItsFile() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        for (Object o : TemplateAssets.list(manifest.get("placeholders"))) {
            Map<String, Object> p = TemplateAssets.obj(o);
            String file = str(p, "file");
            String token = str(p, "token");
            assertEquals(token + " occurs once in " + file, 1,
                    wholeTokens(TemplateAssets.read(TemplateAssets.file(file)), token));
        }
    }

    @Test
    public void thePlaceholderTokensAreTheTeamConstants() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Map<String, String> byMeaning = new HashMap<String, String>();
        for (Object o : TemplateAssets.list(manifest.get("placeholders"))) {
            Map<String, Object> p = TemplateAssets.obj(o);
            byMeaning.put(str(p, "meaning"), str(p, "token"));
        }
        assertEquals("\"" + RobotConstants.Team.NUMBER + "\"", byMeaning.get("teamNumber"));
        assertEquals("\"" + RobotConstants.Team.NAME + "\"", byMeaning.get("teamName"));
        assertEquals("\"" + RobotConstants.Team.ROBOT_NAME + "\"", byMeaning.get("robotName"));
    }

    /** Whole occurrences, as New project counts them: a token that starts or ends with a letter or digit needs a
     * border. */
    static int wholeTokens(String text, String token) {
        String before = Character.isLetterOrDigit(token.charAt(0)) ? "(?<![\\p{L}\\p{N}])" : "";
        String after = Character.isLetterOrDigit(token.charAt(token.length() - 1)) ? "(?![\\p{L}\\p{N}])" : "";
        Matcher m = Pattern.compile(before + Pattern.quote(token) + after).matcher(text);
        int n = 0;
        while (m.find()) n++;
        return n;
    }

    // ------------------------------------------------------------------------------------------------ camera POI

    /** The Robot Editor's example camera. A team that moves its camera changes robot3d.json there, or leaves it. */
    @Test
    public void theCameraPoiMatchesTheVisionConstants() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Map<String, Object> cam = poi("Camera");
        assertNotNull("robot3d.json has a Camera POI", cam);
        assertEquals("camera", cam.get("type"));
        assertEquals("CAMERA_FORWARD_IN" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.CAMERA_FORWARD_IN,
                num(cam.get("xIn")), EPS);
        assertEquals("CAMERA_RIGHT_IN" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.CAMERA_RIGHT_IN,
                -num(cam.get("yIn")), EPS);
        assertEquals("CAMERA_UP_IN" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.CAMERA_UP_IN,
                num(cam.get("zIn")), EPS);
        assertEquals("CAMERA_YAW_DEG" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.CAMERA_YAW_DEG,
                num(cam.get("yawDeg")), EPS);
        assertEquals("CAMERA_PITCH_DEG" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.CAMERA_PITCH_DEG,
                num(cam.get("pitchDeg")) - 90, EPS);
        assertEquals("CAMERA_ROLL_DEG" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.CAMERA_ROLL_DEG,
                num(cam.get("rollDeg")), EPS);
        List<Object> res = TemplateAssets.list(TemplateAssets.obj(cam.get("camera")).get("resolution"));
        assertEquals("WEBCAM_WIDTH_PX" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.WEBCAM_WIDTH_PX,
                num(res.get(0)), EPS);
        assertEquals("WEBCAM_HEIGHT_PX" + TemplateAssets.SET_NUMBER, RobotConstants.Vision.WEBCAM_HEIGHT_PX,
                num(res.get(1)), EPS);
    }

    @Test
    public void robot3dHasTheExamplePoisAndNoModel() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        assertEquals("kinetic.robot3d/1", robot3d.get("format"));
        assertTrue("no model file is shipped", robot3d.containsKey("model") && robot3d.get("model") == null);
        for (String name : new String[]{"Camera", "Intake", "Launcher exit"}) {
            assertNotNull("POI " + name, poi(name));
        }
    }

    private static Map<String, Object> poi(String name) {
        for (Object o : TemplateAssets.list(robot3d.get("pois"))) {
            Map<String, Object> p = TemplateAssets.obj(o);
            if (name.equals(p.get("name"))) return p;
        }
        return null;
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** RobotConstants.Hardware's configuration names by field name. */
    private static Map<String, String> hardwareNames() throws IllegalAccessException {
        Map<String, String> names = new LinkedHashMap<String, String>();
        for (Field f : RobotConstants.Hardware.class.getDeclaredFields()) {
            if (Modifier.isStatic(f.getModifiers()) && f.getType() == String.class) {
                names.put(f.getName(), (String) f.get(null));
            }
        }
        return names;
    }

    private static String str(Map<String, Object> o, String key) {
        Object v = o.get(key);
        assertTrue(key + " is a nonempty string in " + o.get("id"), v instanceof String && !((String) v).isEmpty());
        return (String) v;
    }

    private static double num(Object v) {
        assertTrue("a number: " + v, v instanceof Number);
        return ((Number) v).doubleValue();
    }

    private static List<String> strings(Object v) {
        List<String> out = new ArrayList<String>();
        if (v == null) return out;
        for (Object o : TemplateAssets.list(v)) out.add((String) o);
        return out;
    }

    private static void assertNull(String msg, Object v) {
        assertTrue(msg + ": expected nothing, was " + v, v == null);
    }
}
