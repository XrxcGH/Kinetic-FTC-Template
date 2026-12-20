package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.localization.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;

/**
 * The one place an IO class is chosen from a {@link HardwareSelection}. Each choice is an enum naming the class that
 * backs the axis, so tests check the choice without hardware. Mechanisms keep their own {@code IOHardware} classes and
 * read {@link Resolved} values, so they have no entry here.
 *
 * <p>Nothing calls this class yet: {@code Robot.HardwareParts} moves to it in a later lane, together with the
 * {@code Drive} interface that a tank drive needs. Until then the robot builds exactly what it builds today.
 */
public final class Backends {
    /** The class that drives the wheels. */
    public enum DriveIo {
        /** {@code MecanumDrive}: mecanum, and X-drive (the same TeleOp mixing on normalized powers). */
        MECANUM_DRIVE,
        /** {@code TankDrive}, which arrives with the tank lane. */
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
     * Builds the selected localizer through {@code Localizers.create}, which keeps throwing on an id it does not
     * build. Call it at INIT, with the robot still.
     *
     * @throws IllegalArgumentException for an unknown id, or for {@code driveEncoders} until its localizer ships
     */
    public static Localizer localizer(HardwareMap hardwareMap, HardwareSelection s) {
        HardwareSelection.Odometry o = s.odometry().value;
        return Localizers.create(hardwareMap, o != null ? o.id : s.odometry().raw);
    }
}
