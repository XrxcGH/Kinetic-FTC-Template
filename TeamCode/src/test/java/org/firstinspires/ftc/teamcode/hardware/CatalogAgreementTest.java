// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.auto.KineticRobotConfig;
import com.kinetic.core.Json;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.motors.GoBILDA5201Series;
import com.qualcomm.hardware.motors.GoBILDA5202Series;
import com.qualcomm.hardware.motors.Matrix12vMotor;
import com.qualcomm.hardware.motors.NeveRest20Gearmotor;
import com.qualcomm.hardware.motors.NeveRest3_7GearmotorV1;
import com.qualcomm.hardware.motors.NeveRest40Gearmotor;
import com.qualcomm.hardware.motors.NeveRest60Gearmotor;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;
import com.qualcomm.hardware.motors.RevRobotics40HdHexMotor;
import com.qualcomm.hardware.motors.RevRoboticsCoreHexMotor;
import com.qualcomm.hardware.motors.RevRoboticsUltraPlanetaryHdHexMotor;
import com.qualcomm.hardware.motors.StudicaMaverickMotor;
import com.qualcomm.hardware.motors.TetrixMotor;
import com.qualcomm.robotcore.hardware.configuration.UnspecifiedMotor;

import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Map;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Catalog agrees with its sources: the motor rows equal the catalog Kinetic's test kit bundles (no unchecked third
 * copy), the motor selector ids are the catalog's plus sdk and custom, the rows with an exact SDK type agree with it,
 * the goBILDA series type agrees with one row only, every SDK motor type has a trust level, and the pods equal the
 * SDK's private float constants. Selector ids match the vocabularies Kinetic and team code already own.
 */
public class CatalogAgreementTest {
    /** Where Kinetic's test kit ({@code TeamCode/libs/kinetic-testkit.jar}) bundles {@code motorCatalog.json}. */
    private static final String TESTKIT_CATALOG = "com/kinetic/testkit/motorCatalog.json";

    @SuppressWarnings("unchecked")
    private static List<Map<String, Object>> testkitCatalog() throws IOException {
        InputStream in = CatalogAgreementTest.class.getClassLoader().getResourceAsStream(TESTKIT_CATALOG);
        assertNotNull(TESTKIT_CATALOG + " is missing: TeamCode/libs/kinetic-testkit.jar must be on the test classpath",
                in);
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        try {
            byte[] buf = new byte[8192];
            int n;
            while ((n = in.read(buf)) > 0) out.write(buf, 0, n);
        } finally {
            in.close();
        }
        return (List<Map<String, Object>>) Json.parse(new String(out.toByteArray(), "UTF-8"));
    }

    private static double num(Map<String, Object> row, String key) {
        Object v = row.get(key);
        assertTrue(row.get("id") + "." + key, v instanceof Number);
        return ((Number) v).doubleValue();
    }

    // ------------------------------------------------------------------------------------------------ motors

    @Test
    public void motorRowsEqualTheTestkitCatalog() throws IOException {
        List<Map<String, Object>> rows = testkitCatalog();
        List<Catalog.Motor> motors = Catalog.motors();
        List<String> catIds = new ArrayList<String>();
        for (Map<String, Object> r : rows) catIds.add((String) r.get("id"));
        List<String> ids = new ArrayList<String>();
        for (Catalog.Motor m : motors) ids.add(m.id);
        assertEquals(catIds, ids);
        for (int i = 0; i < rows.size(); i++) {
            Map<String, Object> r = rows.get(i);
            Catalog.Motor m = motors.get(i);
            assertEquals(m.id + " freeRpm", num(r, "freeRpm"), m.freeRpm, 0);
            assertEquals(m.id + " encoderCountsPerRev", num(r, "encoderCountsPerRev"), m.countsPerRev, 0);
            assertEquals(m.id + " nominalVolts", num(r, "nominalVolts"), m.nominalVolts, 0);
            assertEquals(m.id + " provenance", "datasheet", r.get("provenance"));
        }
    }

    @Test
    public void motorSelectorIdsAreTheCatalogsPlusSdkAndCustom() throws IOException {
        List<String> expected = new ArrayList<String>();
        for (Map<String, Object> r : testkitCatalog()) expected.add((String) r.get("id"));
        expected.add("sdk");
        expected.add("custom");
        assertEquals(expected, Catalog.motorSelectorIds());
        HardwareSelection s = HardwareSelection.resolve(HardwareFixtures.plain(), Inventory.empty());
        assertEquals(expected, s.driveMotor().validIds);
        for (HardwareSelection.Mechanism m : HardwareSelection.Mechanism.values()) {
            assertEquals(m.label, expected, s.mechanismMotor(m).validIds);
        }
    }

    private static void assertSdkAgrees(String id, Class<?> sdkType) {
        Catalog.Motor row = Catalog.motor(id);
        Inventory.MotorType t = Inventory.MotorType.ofSdkClass(sdkType);
        assertEquals(id + " ticks", t.ticksPerRev, row.countsPerRev, 0);
        assertEquals(id + " rpm", t.maxRpm, row.freeRpm, 0);
        assertEquals(id + " type", t.xmlTag, row.sdkTypeTag());
        assertSame(Catalog.SdkTrust.EXACT, Catalog.sdkTrust(t.xmlTag));
    }

    @Test
    public void rowsWithAnExactSdkTypeAgreeWithIt() {
        assertSdkAgrees("rev-hd-hex-20-spur", RevRobotics20HdHexMotor.class);
        assertSdkAgrees("rev-hd-hex-40-spur", RevRobotics40HdHexMotor.class);
    }

    /** The one goBILDA series type agrees with gobilda-5203-60 only (2786 against 2786.2), so it is never compared. */
    @Test
    public void theGoBildaSeriesTypeAgreesWithOneRowOnly() {
        Inventory.MotorType series = Inventory.MotorType.ofSdkClass(GoBILDA5202Series.class);
        for (Catalog.Motor m : Catalog.motors()) {
            if (!series.xmlTag.equals(m.sdkTypeTag())) continue;
            boolean agrees = HardwareFixtures.near(m.countsPerRev, series.ticksPerRev, 1e-4)
                    && m.freeRpm == series.maxRpm;
            assertEquals(m.id, "gobilda-5203-60".equals(m.id), agrees);
        }
        assertSame(Catalog.SdkTrust.SERIES, Catalog.sdkTrust(series.xmlTag));
    }

    /** Every motor type the SDK annotates has a trust level; only the one-gearbox types are exact. */
    @Test
    public void everySdkMotorTypeHasATrustLevel() {
        Class<?>[] exact = {RevRobotics20HdHexMotor.class, RevRobotics40HdHexMotor.class,
                RevRoboticsCoreHexMotor.class, NeveRest20Gearmotor.class, NeveRest40Gearmotor.class,
                NeveRest60Gearmotor.class, NeveRest3_7GearmotorV1.class, StudicaMaverickMotor.class, TetrixMotor.class,
                Matrix12vMotor.class};
        for (Class<?> c : exact) {
            assertSame(c.getSimpleName(), Catalog.SdkTrust.EXACT,
                    Catalog.sdkTrust(Inventory.MotorType.ofSdkClass(c).xmlTag));
        }
        assertSame(Catalog.SdkTrust.SERIES, trust(GoBILDA5202Series.class));
        assertSame(Catalog.SdkTrust.ULTRAPLANETARY, trust(RevRoboticsUltraPlanetaryHdHexMotor.class));
        assertSame(Catalog.SdkTrust.UNSPECIFIED, trust(UnspecifiedMotor.class));
        assertSame(Catalog.SdkTrust.UNSETTLED, trust(GoBILDA5201Series.class));
        assertSame(Catalog.SdkTrust.UNKNOWN, Catalog.sdkTrust("SomeTeamMotor"));
        assertEquals("NeveRest20Gearmotor", Catalog.neveRest20Tag());
    }

    private static Catalog.SdkTrust trust(Class<?> c) {
        return Catalog.sdkTrust(Inventory.MotorType.ofSdkClass(c).xmlTag);
    }

    @Test
    public void everyCatalogSdkTypeIsAnSdkMotorType() {
        for (Catalog.Motor m : Catalog.motors()) {
            if (m.sdkType == null) continue;
            Inventory.MotorType t = Inventory.MotorType.ofSdkClass(m.sdkType);
            assertNotSame(m.id, Catalog.SdkTrust.UNKNOWN, Catalog.sdkTrust(t.xmlTag));
        }
    }

    // ------------------------------------------------------------------------------------------------ pods

    /**
     * The SDK's private pod constant, read by reflection; the literal from {@code GoBildaPinpointDriver.java:103-104}
     * (FTC SDK 12.0.0), pinned here, only when the driver class cannot load in a JVM test. A renamed or removed field
     * fails the test instead of falling back, so a changed SDK is never compared against the pinned copy alone.
     */
    private static float sdkPod(String field, float pinned) throws NoSuchFieldException, IllegalAccessException {
        Field f;
        try {
            f = GoBildaPinpointDriver.class.getDeclaredField(field);
        } catch (LinkageError e) {
            return pinned;
        }
        f.setAccessible(true);
        try {
            return f.getFloat(null);
        } catch (LinkageError e) {
            return pinned;
        }
    }

    @Test
    public void podsEqualTheSdkConstantsAsFloat() throws Exception {
        // The pinned literals (GoBildaPinpointDriver.java:103-104), checked whichever path sdkPod takes.
        assertEquals(19.89436789f, Catalog.Pod.GOBILDA_4BAR.ticksPerMm, 0f);
        assertEquals(13.26291192f, Catalog.Pod.GOBILDA_SWINGARM.ticksPerMm, 0f);
        assertEquals(sdkPod("goBILDA_4_BAR_POD", 19.89436789f), Catalog.Pod.GOBILDA_4BAR.ticksPerMm, 0f);
        assertEquals(sdkPod("goBILDA_SWINGARM_POD", 13.26291192f), Catalog.Pod.GOBILDA_SWINGARM.ticksPerMm, 0f);
        assertSame(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD, Catalog.Pod.GOBILDA_4BAR.sdkPod);
        assertSame(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD,
                Catalog.Pod.GOBILDA_SWINGARM.sdkPod);
        assertEquals(GoBildaPinpointDriver.GoBildaOdometryPods.values().length, Catalog.Pod.values().length);
    }

    // ------------------------------------------------------------------------------------------------ vocabularies

    @Test
    public void selectorIdsComeFromVocabulariesKineticAndTeamCodeOwn() {
        HardwareSelection s = HardwareSelection.resolve(HardwareFixtures.plain(), Inventory.empty());
        assertEquals(new HashSet<String>(Arrays.asList(KineticRobotConfig.DRIVETRAINS)),
                new HashSet<String>(s.drivetrain().validIds));
        assertTrue(s.odometry().validIds.containsAll(Arrays.asList(Localizers.TYPES)));
        assertEquals(Arrays.asList("auto", Vision.WEBCAM, Vision.LIMELIGHT), s.vision().validIds);
        assertEquals(Arrays.asList("gobilda-4bar", "gobilda-swingarm", "custom"), s.pod().validIds);
    }
}
