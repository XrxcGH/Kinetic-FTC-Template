package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.Kinetic;
import com.kinetic.KineticDrive;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticProject;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIO;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIOHardware;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.drive.TankDrive;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;

/**
 * The one place an IO class is chosen from a {@link HardwareSelection}. Each choice is an enum naming the class that
 * backs the axis, so tests check the choice without hardware. Mechanisms keep their own {@code IOHardware} classes and
 * read {@link Resolved} values, so they have no entry here.
 *
 * <p>{@code Robot.HardwareParts} builds the drive here ({@link #drive(HardwareMap, HardwareSelection, Resolved,
 * KineticDrivetrains.PoseSource)}), by the project's {@code robot.drivetrain}, and the localizer
 * ({@link #localizer(HardwareMap, HardwareSelection, Resolved)}); each takes the setup's {@link Resolved} ticks. The
 * other axes move here in later lanes; until then the robot builds them as it does today.
 */
public final class Backends {
    /** The class that drives the wheels. */
    public enum DriveIo {
        /** {@code MecanumDrive}: mecanum, and X-drive (the same TeleOp mixing on normalized powers). */
        MECANUM_DRIVE,
        /** {@code TankDrive}. */
        TANK_DRIVE
    }

    /** The class that tracks the pose. */
    public enum LocalizerIo {
        PINPOINT,
        OTOS,
        DEAD_WHEELS_3,
        DEAD_WHEELS_2,
        /** The drive-encoder localizer, which arrives with a later lane. */
        DRIVE_ENCODERS
    }

    /** The vision IO class, or none while {@code Vision.ENABLED} is false. */
    public enum VisionIo {
        OFF,
        /** {@code WebcamAprilTagVisionIO}. */
        WEBCAM,
        /** {@code LimelightVisionIO}. */
        LIMELIGHT
    }

    /** What drives the indicator light. */
    public enum LedIo {
        /** A {@code Servo} (the goBILDA RGB Indicator Light). */
        SERVO,
        /** A {@code RevBlinkinLedDriver}. */
        BLINKIN,
        NONE
    }

    private Backends() {
    }

    /** The drive class for the selected drivetrain, or null when it has none (an unknown id, or swerve). */
    public static DriveIo drive(HardwareSelection s) {
        HardwareSelection.Drivetrain d = s.drivetrain().value;
        if (d == null) return null;
        switch (d) {
            case MECANUM:
            case XDRIVE:
                return DriveIo.MECANUM_DRIVE;
            case TANK:
                return DriveIo.TANK_DRIVE;
            default:
                return null;
        }
    }

    /** The localizer class for the selected odometry, or null for an unknown id. */
    public static LocalizerIo localizer(HardwareSelection s) {
        HardwareSelection.Odometry o = s.odometry().value;
        if (o == null) return null;
        switch (o) {
            case PINPOINT:
                return LocalizerIo.PINPOINT;
            case OTOS:
                return LocalizerIo.OTOS;
            case DEAD_WHEELS_3:
                return LocalizerIo.DEAD_WHEELS_3;
            case DEAD_WHEELS_2:
                return LocalizerIo.DEAD_WHEELS_2;
            default:
                return LocalizerIo.DRIVE_ENCODERS;
        }
    }

    /** The vision class: OFF while vision is disabled or its id is unknown. */
    public static VisionIo vision(HardwareSelection s) {
        HardwareSelection.VisionBackend v = s.vision().value;
        if (!s.inputs().visionEnabled || v == null) return VisionIo.OFF;
        return v == HardwareSelection.VisionBackend.LIMELIGHT ? VisionIo.LIMELIGHT : VisionIo.WEBCAM;
    }

    /** The light's driver: NONE for {@code none} or an unknown id. */
    public static LedIo leds(HardwareSelection s) {
        HardwareSelection.Leds l = s.leds().value;
        if (l == null) return LedIo.NONE;
        switch (l) {
            case GOBILDA_RGB:
                return LedIo.SERVO;
            case BLINKIN:
                return LedIo.BLINKIN;
            default:
                return LedIo.NONE;
        }
    }

    /**
     * Builds the drive for the selected drivetrain on the robot: {@link MecanumDrive} for mecanum and X-drive, or
     * {@link TankDrive} for tank (its back pair only when both back motors are configured), with the Auto Builder
     * project's wheel math, {@code resolved}'s drive ticks, and topics under {@link Drive#TOPIC_NAME}. Call it at
     * INIT, after the setup check, which stops INIT for a drivetrain with no drive.
     *
     * @throws IllegalArgumentException for a drivetrain with no drive (an unknown id, or swerve)
     */
    public static Drive drive(HardwareMap hardwareMap, HardwareSelection s, Resolved resolved,
            KineticDrivetrains.PoseSource poseSource) {
        DriveIo kind = requireDrive(s);
        DriveIOHardware io = kind == DriveIo.TANK_DRIVE ? DriveIOHardware.tank(hardwareMap)
                : new DriveIOHardware(hardwareMap);
        return drive(kind, io, io.hasBackPair(), poseSource, KineticAuto.project(), Kinetic.drive(Drive.TOPIC_NAME),
                resolved);
    }

    /**
     * Builds the drive class {@code kind} names on any {@link DriveIO} (a fake in tests), with the ticks
     * {@code RobotConstants} resolves to ({@link Resolved#fromConstants()}). {@code backPair} matters only for a tank
     * drive; {@code project} null uses the library's defaults, and {@code telemetry} null publishes nothing.
     */
    public static Drive drive(DriveIo kind, DriveIO io, boolean backPair, KineticDrivetrains.PoseSource poseSource,
            KineticProject project, KineticDrive telemetry) {
        return drive(kind, io, backPair, poseSource, project, telemetry, Resolved.fromConstants());
    }

    /** As above, with these resolved ticks (null: {@link Resolved#fromConstants()}). */
    public static Drive drive(DriveIo kind, DriveIO io, boolean backPair, KineticDrivetrains.PoseSource poseSource,
            KineticProject project, KineticDrive telemetry, Resolved resolved) {
        if (kind == DriveIo.TANK_DRIVE) return new TankDrive(io, poseSource, backPair, project, telemetry, resolved);
        return new MecanumDrive(io, poseSource, project, telemetry, resolved);
    }

    /** The drive class for this selection, or an exception naming the drivetrain that has none. */
    public static DriveIo requireDrive(HardwareSelection s) {
        DriveIo kind = drive(s);
        if (kind == null) {
            throw new IllegalArgumentException(s.drivetrain().constant + " is \"" + s.drivetrain().raw
                    + "\", which has no drive here. Use mecanum, tank, or xdrive.");
        }
        return kind;
    }

    /**
     * Builds the selected localizer through {@code Localizers.create}, which keeps throwing on an id it does not
     * build, with {@code resolved}'s pod ticks (the Pinpoint rule for a Pinpoint). Call it at INIT, with the robot
     * still.
     *
     * @throws IllegalArgumentException for an unknown id, or for {@code driveEncoders} until its localizer ships
     */
    public static Localizer localizer(HardwareMap hardwareMap, HardwareSelection s, Resolved resolved) {
        HardwareSelection.Odometry o = s.odometry().value;
        return Localizers.create(hardwareMap, o != null ? o.id : s.odometry().raw, resolved);
    }
}
