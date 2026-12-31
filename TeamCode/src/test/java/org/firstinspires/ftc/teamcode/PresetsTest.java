// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticRobotConfig;
import com.kinetic.core.AssetProvider;
import com.kinetic.core.AutoFiles;
import com.kinetic.core.Json;

import org.firstinspires.ftc.teamcode.hardware.Backends;
import org.firstinspires.ftc.teamcode.hardware.Catalog;
import org.firstinspires.ftc.teamcode.hardware.HardwareSelection;
import org.firstinspires.ftc.teamcode.hardware.Inventory;
import org.firstinspires.ftc.teamcode.hardware.SetupReport;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizer;
import org.junit.After;
import org.junit.Before;
import org.junit.BeforeClass;
import org.junit.Test;

import java.nio.charset.Charset;
import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.regex.Pattern;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

/**
 * The kit presets in kinetic.template.json, which Kinetic's New project dialog applies once, as literals:
 * <ul>
 *   <li>{@code tiers} holds {@code starter}, {@code standard}, and {@code advanced}; each writes only the sensing
 *       selectors (never the chassis or the drive motor), and each value is one of its target's {@code enumValues};</li>
 *   <li>{@code chassisPresets} write only {@code robot.drivetrain} (an id the library knows),
 *       {@code Setup.DRIVE_MOTOR} (a catalog id or {@code sdk}), and {@code Localizer.TYPE} (the kits hold no odometry
 *       sensor, so the shipped {@code pinpoint} would stop INIT);</li>
 *   <li>each kit, and the starter tier, passes the setup check and builds its localizer on its own hardware;</li>
 *   <li>every key is a real target id, {@code robot.drivetrain}, or the dialog's {@code label} and
 *       {@code description}; every value is a selector id, so no preset carries a dimension, and no label or
 *       description carries a number, so none carries a team number.</li>
 * </ul>
 */
public class PresetsTest {
    private static final Set<String> TIERS = new HashSet<String>(Arrays.asList("starter", "standard", "advanced"));
    /** The dialog's text keys; target ids always contain a dot, so these never collide with one. */
    private static final Set<String> TEXT_KEYS = new HashSet<String>(Arrays.asList("label", "description"));
    /** The project's drivetrain switch, which is not a map target. */
    private static final String DRIVETRAIN = "robot.drivetrain";
    private static final String DRIVE_MOTOR = "Setup.DRIVE_MOTOR";
    private static final String LOCALIZER = "Localizer.TYPE";
    /** What a tier may write: the sensing selectors. */
    private static final Set<String> TIER_KEYS = new HashSet<String>(Arrays.asList("Localizer.TYPE",
            "Vision.BACKEND"));
    /** What a chassis preset may write: ids only. */
    private static final Set<String> CHASSIS_KEYS = new HashSet<String>(Arrays.asList(DRIVETRAIN, DRIVE_MOTOR,
            LOCALIZER));
    /** A number standing alone (not part of a word such as "3A"). */
    private static final Pattern NUMBER = Pattern.compile("(?<![\\p{L}\\p{N}.-])\\p{N}+(?:\\.\\p{N}+)?(?![\\p{L}\\p{N}])");

    private static Map<String, Object> tiers;
    private static Map<String, Object> chassis;
    private static final Map<String, Map<String, Object>> TARGETS = new HashMap<String, Map<String, Object>>();

    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        constants.install();
    }

    @After
    public void tearDown() {
        constants.restore();
    }

    @BeforeClass
    public static void readFiles() {
        Map<String, Object> manifest = TemplateAssets.json("kinetic.template.json");
        tiers = TemplateAssets.obj(manifest.get("tiers"));
        chassis = TemplateAssets.obj(manifest.get("chassisPresets"));
        for (Object t : TemplateAssets.list(manifest.get("targets"))) {
            Map<String, Object> target = TemplateAssets.obj(t);
            TARGETS.put((String) target.get("id"), target);
        }
    }

    @Test
    public void theTiersAreStarterStandardAndAdvanced() {
        assertEquals(TIERS, tiers.keySet());
    }

    @Test
    public void aTierWritesOnlySensingSelectors() {
        for (Map.Entry<String, Object> tier : tiers.entrySet()) {
            Map<String, Object> values = values(tier.getValue());
            assertFalse(tier.getKey() + " writes something", values.isEmpty());
            for (String key : values.keySet()) {
                assertTrue(tier.getKey() + ": a tier never sets " + key + " (the chassis and the drive motor are their "
                        + "own choice)", TIER_KEYS.contains(key));
            }
        }
    }

    @Test
    public void everyTierValueIsOneOfItsTargetsIds() {
        for (Map.Entry<String, Object> tier : tiers.entrySet()) {
            for (Map.Entry<String, Object> e : values(tier.getValue()).entrySet()) {
                Map<String, Object> target = TARGETS.get(e.getKey());
                assertNotNull(tier.getKey() + ": " + e.getKey() + " is a target id", target);
                assertEquals(e.getKey() + " is a selector", "enum", target.get("valueKind"));
                assertTrue(tier.getKey() + ": " + e.getKey() + " = " + e.getValue() + " is one of "
                        + target.get("enumValues"), enumValues(target).contains(e.getValue()));
            }
        }
    }

    @Test
    public void aChassisPresetWritesTheDrivetrainTheDriveMotorAndTheLocalizerOnly() {
        assertFalse("at least one chassis preset", chassis.isEmpty());
        for (Map.Entry<String, Object> preset : chassis.entrySet()) {
            Map<String, Object> values = values(preset.getValue());
            assertEquals(preset.getKey(), CHASSIS_KEYS, values.keySet());
            assertTrue(preset.getKey() + ": " + values.get(DRIVETRAIN) + " is a drivetrain id",
                    Arrays.asList(KineticRobotConfig.DRIVETRAINS).contains(values.get(DRIVETRAIN)));
            assertFalse(preset.getKey() + ": swerve is reserved (no FTC runtime), so INIT refuses it",
                    HardwareSelection.Drivetrain.SWERVE.id.equals(values.get(DRIVETRAIN)));
            assertTrue(preset.getKey() + ": " + values.get(DRIVE_MOTOR) + " is a catalog id or sdk",
                    Catalog.motor((String) values.get(DRIVE_MOTOR)) != null
                            || Catalog.SDK.equals(values.get(DRIVE_MOTOR)));
            assertTrue(preset.getKey() + ": the drive motor is one of the target's ids",
                    enumValues(TARGETS.get(DRIVE_MOTOR)).contains(values.get(DRIVE_MOTOR)));
            assertTrue(preset.getKey() + ": the localizer is one of the target's ids",
                    enumValues(TARGETS.get(LOCALIZER)).contains(values.get(LOCALIZER)));
        }
    }

    /**
     * A new project from a kit works: on the kit's own hardware (two drive motors and the hub IMU, no odometry sensor)
     * the setup check passes and the localizer it selects can be built.
     */
    @Test
    public void everyKitPassesSetupAndBuildsItsLocalizer() {
        for (Map.Entry<String, Object> preset : chassis.entrySet()) {
            assertSetupPassesAndLocalizerBuilds(preset.getKey(), values(preset.getValue()),
                    RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Hardware.FRONT_RIGHT);
        }
    }

    /** The starter tier, for a robot with no odometry sensor, works on the shipped mecanum drive. */
    @Test
    public void theStarterTierPassesSetupAndBuildsItsLocalizer() {
        assertSetupPassesAndLocalizerBuilds("starter", values(tiers.get("starter")),
                RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Hardware.FRONT_RIGHT,
                RobotConstants.Hardware.BACK_LEFT, RobotConstants.Hardware.BACK_RIGHT);
    }

    private static void assertSetupPassesAndLocalizerBuilds(String preset, Map<String, Object> values,
            String... motors) {
        Map<String, Object> projectJson = TemplateAssets.json("kinetic.project.json");
        if (values.containsKey(DRIVETRAIN)) {
            TemplateAssets.obj(projectJson.get("robot")).put("drivetrain", values.get(DRIVETRAIN));
            projectJson.remove("holonomic"); // the app writes it with the team's drivetrain, and it must fit this one
        }
        final byte[] project = Json.write(projectJson).getBytes(Charset.forName("UTF-8"));
        KineticAuto.setFiles(new AutoFiles(null, new AssetProvider() {
            @Override
            public byte[] read(String path) {
                return path.endsWith(AutoFiles.PROJECT_FILE) ? project : null;
            }
        }));
        try {
            HardwareSelection.Inputs in = HardwareSelection.Inputs.fromConstants(KineticAuto.project());
            if (values.containsKey(DRIVE_MOTOR)) in.driveMotor = (String) values.get(DRIVE_MOTOR);
            if (values.containsKey(LOCALIZER)) in.odometry = (String) values.get(LOCALIZER);
            Inventory.Builder configured = Inventory.builder().imu(RobotConstants.Hardware.IMU);
            FakeHardwareMap hardware = new FakeHardwareMap();
            hardware.imu(RobotConstants.Hardware.IMU);
            for (String motor : motors) {
                configured.motor(motor, null);
                hardware.motor(motor);
            }
            Inventory inventory = configured.build();
            HardwareSelection selection = HardwareSelection.resolve(in, inventory);
            SetupReport setup = SetupReport.build(selection, inventory, null);
            try {
                setup.requireDriveReady();
            } catch (IllegalStateException e) {
                throw new AssertionError(preset + ": " + e.getMessage());
            }
            Localizer localizer = Backends.localizer(hardware.map, selection, setup.resolved());
            assertEquals(preset, selection.odometry().value.id, localizer.type());
            localizer.update();
            assertFalse(preset + ": " + localizer.status(), localizer.status().startsWith("error"));
        } finally {
            KineticAuto.setFiles(null);
        }
    }

    /** Ids only: every value is a string id, never a number, and the dialog text holds no number (so no team number). */
    @Test
    public void noPresetCarriesADimensionOrATeamNumber() {
        for (Map<String, Object> group : Arrays.asList(tiers, chassis)) {
            for (Map.Entry<String, Object> preset : group.entrySet()) {
                Map<String, Object> p = TemplateAssets.obj(preset.getValue());
                for (String key : TEXT_KEYS) {
                    Object text = p.get(key);
                    assertTrue(preset.getKey() + ": " + key + " is a nonempty string",
                            text instanceof String && !((String) text).isEmpty());
                    assertFalse(preset.getKey() + ": no number in the " + key + " \"" + text + "\"",
                            NUMBER.matcher((String) text).find());
                    assertFalse(preset.getKey() + ": no team name placeholder",
                            ((String) text).contains("XXXX"));
                }
                for (Map.Entry<String, Object> e : values(p).entrySet()) {
                    assertTrue(preset.getKey() + ": " + e.getKey() + " is an id, not a number",
                            e.getValue() instanceof String);
                    assertTrue(preset.getKey() + ": " + e.getKey() + " is a target id or " + DRIVETRAIN,
                            DRIVETRAIN.equals(e.getKey()) || TARGETS.containsKey(e.getKey()));
                    assertFalse(preset.getKey() + ": " + e.getKey() + " is not a measurement",
                            TARGETS.containsKey(e.getKey()) && !"enum".equals(TARGETS.get(e.getKey()).get("valueKind")));
                }
            }
        }
    }

    /** A preset's values: every key but the dialog's text. */
    private static Map<String, Object> values(Object preset) {
        Map<String, Object> out = new HashMap<String, Object>(TemplateAssets.obj(preset));
        out.keySet().removeAll(TEXT_KEYS);
        return out;
    }

    private static List<Object> enumValues(Map<String, Object> target) {
        return TemplateAssets.list(target.get("enumValues"));
    }
}
