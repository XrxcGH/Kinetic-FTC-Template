// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.firstinspires.ftc.teamcode.hardware.HardwareSelection.Odometry;
import org.firstinspires.ftc.teamcode.hardware.HardwareSelection.Source;
import org.junit.Assume;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.IMU;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.LED;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.LIMELIGHT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.OTOS;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PAR_LEFT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PAR_RIGHT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PERP;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PINPOINT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.WEBCAM;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.GOBILDA;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.driveMotors;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.plain;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.shipped;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

/**
 * HardwareSelection's detection under {@code auto} (by SDK type first, then name), an explicit id
 * winning over detection, and Backends' choice of IO class for each selection, including today's shipped choice.
 */
public class DetectionTest {
    private static HardwareSelection select(HardwareSelection.Inputs in, Inventory inv) {
        return HardwareSelection.resolve(in, inv);
    }

    private static HardwareSelection autoOdometry(Inventory inv) {
        HardwareSelection.Inputs in = plain();
        in.odometry = HardwareSelection.AUTO;
        return select(in, inv);
    }

    @Test
    public void odometryDetectionFollowsTheStatedOrder() {
        HardwareFixtures.assumeDeadWheelsHaveTheirOwnPorts();
        HardwareSelection s = autoOdometry(driveMotors(GOBILDA).pinpoint(PINPOINT + "2").otos(OTOS).build());
        assertEquals(Odometry.PINPOINT, s.odometry().value);
        assertEquals(Source.DETECTED, s.odometry().source);
        assertEquals(Odometry.OTOS, autoOdometry(driveMotors(GOBILDA).otos(OTOS).build()).odometry().value);
        assertEquals(Odometry.DEAD_WHEELS_3, autoOdometry(driveMotors(GOBILDA).motor(PAR_LEFT, null)
                .motor(PAR_RIGHT, null).motor(PERP, null).imu(IMU).build()).odometry().value);
        assertEquals(Odometry.DEAD_WHEELS_2, autoOdometry(driveMotors(GOBILDA).motor(PAR_LEFT, null)
                .motor(PERP, null).imu(IMU).build()).odometry().value);
        // Two dead wheels without an IMU, and an empty configuration, fall through to the drive encoders.
        HardwareSelection none = autoOdometry(driveMotors(GOBILDA).motor(PAR_LEFT, null).motor(PERP, null).build());
        assertEquals(Odometry.DRIVE_ENCODERS, none.odometry().value);
        assertEquals(Source.FALLBACK, none.odometry().source);
        assertEquals(Odometry.DRIVE_ENCODERS, autoOdometry(Inventory.empty()).odometry().value);
    }

    @Test
    public void anExplicitIdWinsOverDetection() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "otos";
        HardwareSelection s = select(in, driveMotors(GOBILDA).pinpoint(PINPOINT).build());
        assertEquals(Odometry.OTOS, s.odometry().value);
        assertEquals(Source.TYPED, s.odometry().source);
    }

    @Test
    public void visionDetectionPrefersTheLimelight() {
        HardwareSelection.Inputs in = plain();
        in.visionBackend = HardwareSelection.AUTO;
        assertEquals(HardwareSelection.VisionBackend.LIMELIGHT,
                select(in, Inventory.builder().limelight(LIMELIGHT).webcam(WEBCAM).build()).vision().value);
        HardwareSelection webcam = select(in, Inventory.builder().webcam(WEBCAM).build());
        assertEquals(HardwareSelection.VisionBackend.WEBCAM, webcam.vision().value);
        assertEquals(Source.DETECTED, webcam.vision().source);
        HardwareSelection fallback = select(in, Inventory.empty());
        assertEquals(HardwareSelection.VisionBackend.WEBCAM, fallback.vision().value);
        assertEquals(Source.FALLBACK, fallback.vision().source);
    }

    @Test
    public void lightDetectionLooksForTheConfiguredLedName() {
        HardwareSelection.Inputs in = plain();
        assertEquals(HardwareSelection.Leds.BLINKIN,
                select(in, Inventory.builder().blinkin(LED).servo(LED).build()).leds().value);
        assertEquals(HardwareSelection.Leds.GOBILDA_RGB, select(in, Inventory.builder().servo(LED).build())
                .leds().value);
        HardwareSelection other = select(in, Inventory.builder().blinkin("lights").build());
        assertEquals(HardwareSelection.Leds.NONE, other.leds().value);
        assertEquals(Source.FALLBACK, other.leds().source);
    }

    @Test
    public void backendsNameTheIoClassForEachSelection() {
        HardwareSelection.Inputs in = plain();
        Inventory inv = Inventory.empty();
        assertEquals(Backends.DriveIo.MECANUM_DRIVE, Backends.drive(select(in, inv)));
        in.drivetrain = "xdrive";
        assertEquals(Backends.DriveIo.MECANUM_DRIVE, Backends.drive(select(in, inv)));
        in.drivetrain = "tank";
        assertEquals(Backends.DriveIo.TANK_DRIVE, Backends.drive(select(in, inv)));
        in.drivetrain = "swerve";
        assertNull(Backends.drive(select(in, inv)));

        for (Odometry o : Odometry.values()) {
            in.odometry = o.id;
            assertEquals(o.name(), Backends.localizer(select(in, inv)).name());
        }
        in.odometry = "nope";
        assertNull(Backends.localizer(select(in, inv)));

        in.visionBackend = "limelight";
        assertEquals(Backends.VisionIo.OFF, Backends.vision(select(in, inv)));
        in.visionEnabled = true;
        assertEquals(Backends.VisionIo.LIMELIGHT, Backends.vision(select(in, inv)));
        in.visionBackend = "webcam";
        assertEquals(Backends.VisionIo.WEBCAM, Backends.vision(select(in, inv)));

        in.leds = "gobildaRgb";
        assertEquals(Backends.LedIo.SERVO, Backends.leds(select(in, inv)));
        in.leds = "blinkin";
        assertEquals(Backends.LedIo.BLINKIN, Backends.leds(select(in, inv)));
        in.leds = "none";
        assertEquals(Backends.LedIo.NONE, Backends.leds(select(in, inv)));
    }

    /** No behavior change: the shipped constants choose what the robot builds today. */
    @Test
    public void theShippedSelectionIsTodaysRobot() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        HardwareSelection s = select(shipped(), Inventory.empty());
        assertEquals(Backends.DriveIo.MECANUM_DRIVE, Backends.drive(s));
        assertEquals(Backends.LocalizerIo.PINPOINT, Backends.localizer(s));
        assertEquals(Backends.VisionIo.OFF, Backends.vision(s));
        assertEquals(Source.PROJECT, s.drivetrain().source);
        assertEquals(Source.TYPED, s.odometry().source);
        assertEquals("gobilda-5203-312", s.driveMotor().value.id);
        assertEquals(Catalog.Pod.GOBILDA_4BAR, s.pod().value.pod);
    }

    @Test
    public void aFakeMotorTypeReadsTheSdkAnnotations() {
        Inventory.MotorType t = Inventory.MotorType.ofSdkClass(
                com.qualcomm.hardware.motors.RevRobotics20HdHexMotor.class);
        assertEquals("RevRobotics20HDHexMotor", t.xmlTag);
        assertEquals(560, t.ticksPerRev, 0);
        assertEquals(300, t.maxRpm, 0);
    }
}
