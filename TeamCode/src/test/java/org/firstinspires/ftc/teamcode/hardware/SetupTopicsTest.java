// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.IMU;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.LIMELIGHT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.OTOS;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PINPOINT;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.GOBILDA;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.driveMotors;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.plain;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * The resolved selection as {@code Setup/<target id>} topics: one per selector with a
 * constant (its resolved id, never {@code auto}) and one per derivable ticks field (its resolved number), all sent
 * once, and a ticks topic sent again only when its value changes.
 */
public class SetupTopicsTest {
    /** Records every put, in order, and the last value of each topic. */
    static final class Recorder implements SetupTopics.Sink {
        final List<String> sent = new ArrayList<String>();
        final Map<String, Object> last = new LinkedHashMap<String, Object>();

        @Override
        public void put(String name, String value) {
            sent.add(name);
            last.put(name, value);
        }

        @Override
        public void put(String name, double value) {
            sent.add(name);
            last.put(name, value);
        }
    }

    private static final List<String> TICKS = Arrays.asList(
            "Setup/Drive.TICKS_PER_REV",
            "Setup/Localizer.PINPOINT_POD_TICKS_PER_MM",
            "Setup/Localizer.DEAD_WHEEL_TICKS_PER_IN",
            "Setup/Mechanisms.Lift.TICKS_PER_IN",
            "Setup/Mechanisms.Arm.TICKS_PER_DEG",
            "Setup/Mechanisms.Turret.TICKS_PER_DEG",
            "Setup/Mechanisms.Flywheel.TICKS_PER_REV");

    private static SetupReport report(HardwareSelection.Inputs in, Inventory inv) {
        return SetupReport.build(HardwareSelection.resolve(in, inv), inv, null);
    }

    private static Inventory pinpointRobot() {
        return driveMotors(GOBILDA).pinpoint(PINPOINT).imu(IMU).build();
    }

    @Test
    public void everySelectorAndTicksFieldIsPublishedOnce() {
        Recorder rec = new Recorder();
        SetupReport r = report(plain(), pinpointRobot());
        SetupTopics topics = new SetupTopics(r, new OverrideRuleTest.Fields(), rec);
        List<String> names = new ArrayList<String>(Arrays.asList(
                "Setup/Setup.DRIVE_MOTOR", "Setup/Setup.ODOMETRY_POD", "Setup/Localizer.TYPE",
                "Setup/Vision.BACKEND"));
        names.addAll(TICKS);
        assertEquals(names, topics.names());

        topics.publish();
        assertEquals(names, rec.sent);
        assertEquals("gobilda-5203-312", rec.last.get("Setup/Setup.DRIVE_MOTOR"));
        assertEquals("gobilda-4bar", rec.last.get("Setup/Setup.ODOMETRY_POD"));
        assertEquals("pinpoint", rec.last.get("Setup/Localizer.TYPE"));
        assertEquals("webcam", rec.last.get("Setup/Vision.BACKEND"));
        Derived d = Derived.of(r.selection(), r.inventory());
        assertEquals(d.driveTicksPerRev(), (Double) rec.last.get("Setup/Drive.TICKS_PER_REV"), 0);
        assertEquals(d.pinpointPodTicksPerMm(), (Double) rec.last.get("Setup/Localizer.PINPOINT_POD_TICKS_PER_MM"), 0);

        // nothing changed: nothing is sent again
        rec.sent.clear();
        topics.update();
        assertEquals(new ArrayList<String>(), rec.sent);
    }

    @Test
    public void autoPublishesWhatItResolvedTo() {
        HardwareFixtures.assumeDeadWheelsHaveTheirOwnPorts();
        HardwareSelection.Inputs in = plain();
        in.odometry = HardwareSelection.AUTO;
        in.visionBackend = HardwareSelection.AUTO;
        Recorder rec = new Recorder();
        new SetupTopics(report(in, driveMotors(GOBILDA).otos(OTOS).limelight(LIMELIGHT).build()),
                new OverrideRuleTest.Fields(), rec).publish();
        assertEquals("otos", rec.last.get("Setup/Localizer.TYPE"));
        assertEquals("limelight", rec.last.get("Setup/Vision.BACKEND"));

        // nothing found: the fallbacks, still never "auto"
        rec = new Recorder();
        new SetupTopics(report(in, driveMotors(GOBILDA).imu(IMU).build()), new OverrideRuleTest.Fields(), rec)
                .publish();
        assertEquals("driveEncoders", rec.last.get("Setup/Localizer.TYPE"));
        assertEquals("webcam", rec.last.get("Setup/Vision.BACKEND"));
        assertFalse(rec.last.containsValue(HardwareSelection.AUTO));
    }

    @Test
    public void anUnknownIdPublishesNothingForItsSelector() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = "gobilda-312";
        Recorder rec = new Recorder();
        new SetupTopics(report(in, pinpointRobot()), new OverrideRuleTest.Fields(), rec).publish();
        assertFalse(rec.last.containsKey("Setup/Setup.DRIVE_MOTOR"));
        assertTrue(rec.last.containsKey("Setup/Localizer.TYPE"));
        assertTrue(rec.last.keySet().containsAll(TICKS));
    }

    @Test
    public void aTypedFieldWinsAndATunedValueIsSentAgain() {
        OverrideRuleTest.Fields f = new OverrideRuleTest.Fields();
        f.drive = 600;
        Recorder rec = new Recorder();
        SetupReport r = report(plain(), pinpointRobot());
        SetupTopics topics = new SetupTopics(r, f, rec);
        topics.publish();
        assertEquals(600.0, (Double) rec.last.get("Setup/Drive.TICKS_PER_REV"), 0);

        rec.sent.clear();
        f.drive = 0; // back to "derive"
        f.pinpoint = 19.95;
        topics.update();
        assertEquals(Arrays.asList("Setup/Drive.TICKS_PER_REV", "Setup/Localizer.PINPOINT_POD_TICKS_PER_MM"), rec.sent);
        assertEquals(Derived.of(r.selection(), r.inventory()).driveTicksPerRev(),
                (Double) rec.last.get("Setup/Drive.TICKS_PER_REV"), 0);
        assertEquals(19.95, (Double) rec.last.get("Setup/Localizer.PINPOINT_POD_TICKS_PER_MM"), 0);

        rec.sent.clear();
        topics.update();
        assertEquals(new ArrayList<String>(), rec.sent);
    }
}
