package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.List;

/**
 * The drive's four motors on the robot. Configuration names come from {@code RobotConstants.Hardware} and motor
 * directions from {@code RobotConstants.Drive}; each motor brakes at zero power and runs without the encoder's speed
 * loop (the drive sends plain powers, and the encoders still report velocity).
 *
 * <p>Directions are applied when this is built, at INIT: after changing one, restart the OpMode.
 */
public final class DriveIOHardware implements DriveIO {
    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;
    private final List<VoltageSensor> voltageSensors;
    /** The last power sent to each motor, so an unchanged power is not written again (each write costs bus time). */
    private final double[] lastPowers = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    /** Finds and sets up the four drive motors; throws if a configuration name is missing, as the SDK does. */
    public DriveIOHardware(HardwareMap hardwareMap) {
        frontLeft = motor(hardwareMap, RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Drive.FRONT_LEFT_DIRECTION);
        frontRight = motor(hardwareMap, RobotConstants.Hardware.FRONT_RIGHT,
                RobotConstants.Drive.FRONT_RIGHT_DIRECTION);
        backLeft = motor(hardwareMap, RobotConstants.Hardware.BACK_LEFT, RobotConstants.Drive.BACK_LEFT_DIRECTION);
        backRight = motor(hardwareMap, RobotConstants.Hardware.BACK_RIGHT, RobotConstants.Drive.BACK_RIGHT_DIRECTION);
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
    }

    private static DcMotorEx motor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(direction);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    @Override
    public void setPowers(double fl, double fr, double bl, double br) {
        write(frontLeft, FRONT_LEFT, fl);
        write(frontRight, FRONT_RIGHT, fr);
        write(backLeft, BACK_LEFT, bl);
        write(backRight, BACK_RIGHT, br);
    }

    private void write(DcMotorEx m, int index, double power) {
        if (power == lastPowers[index]) return;
        lastPowers[index] = power;
        m.setPower(power);
    }

    @Override
    public void readVelocities(double[] out) {
        out[FRONT_LEFT] = frontLeft.getVelocity();
        out[FRONT_RIGHT] = frontRight.getVelocity();
        out[BACK_LEFT] = backLeft.getVelocity();
        out[BACK_RIGHT] = backRight.getVelocity();
    }

    /** The lowest positive reading among the hubs' voltage sensors (the battery sags at the busiest hub), else NaN. */
    @Override
    public double batteryVolts() {
        double lowest = Double.NaN;
        for (VoltageSensor sensor : voltageSensors) {
            double v = sensor.getVoltage();
            if (v > 0 && (Double.isNaN(lowest) || v < lowest)) lowest = v;
        }
        return lowest;
    }
}
