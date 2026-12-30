// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.HubReads;

import java.util.List;

/**
 * The drive's four motors on the robot. Configuration names come from {@code RobotConstants.Hardware} and motor
 * directions from {@code RobotConstants.Drive}; each motor brakes at zero power and runs without the encoder's speed
 * loop (the drive sends plain powers, and the encoders still report velocity).
 *
 * <p>A tank drive ({@link #tank(HardwareMap)}) needs only front left and front right; back left and back right are
 * used when both are configured ({@link #hasBackPair()}). The setup check stops INIT when only one of them is.
 *
 * <p>Directions are applied when this is built, at INIT: after changing one, restart the OpMode.
 */
public final class DriveIOHardware implements DriveIO {
    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    /** Null for a tank drive with no back pair (likewise {@link #backRight}). */
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;
    private final HubReads[] hubs = new HubReads[4];
    private final List<VoltageSensor> voltageSensors;

    /** Finds and sets up the four drive motors; throws if a configuration name is missing, as the SDK does. */
    public DriveIOHardware(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    /**
     * A tank drive's motors: front left and front right (throws if either is missing, as the SDK does), and back left
     * and back right only when both are configured.
     */
    public static DriveIOHardware tank(HardwareMap hardwareMap) {
        return new DriveIOHardware(hardwareMap, true);
    }

    private DriveIOHardware(HardwareMap hardwareMap, boolean backPairOptional) {
        frontLeft = motor(hardwareMap, RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Drive.FRONT_LEFT_DIRECTION);
        frontRight = motor(hardwareMap, RobotConstants.Hardware.FRONT_RIGHT,
                RobotConstants.Drive.FRONT_RIGHT_DIRECTION);
        if (backPairOptional && !(configured(hardwareMap, RobotConstants.Hardware.BACK_LEFT)
                && configured(hardwareMap, RobotConstants.Hardware.BACK_RIGHT))) {
            backLeft = null;
            backRight = null;
        } else {
            backLeft = motor(hardwareMap, RobotConstants.Hardware.BACK_LEFT, RobotConstants.Drive.BACK_LEFT_DIRECTION);
            backRight = motor(hardwareMap, RobotConstants.Hardware.BACK_RIGHT,
                    RobotConstants.Drive.BACK_RIGHT_DIRECTION);
        }
        hubs[FRONT_LEFT] = HubReads.of(frontLeft);
        hubs[FRONT_RIGHT] = HubReads.of(frontRight);
        hubs[BACK_LEFT] = backLeft == null ? hubs[FRONT_LEFT] : HubReads.of(backLeft);
        hubs[BACK_RIGHT] = backRight == null ? hubs[FRONT_RIGHT] : HubReads.of(backRight);
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
    }

    private static boolean configured(HardwareMap hardwareMap, String name) {
        return hardwareMap.tryGet(DcMotorEx.class, name) != null;
    }

    /** Whether back left and back right are driven (always for mecanum and X-drive). */
    public boolean hasBackPair() {
        return backLeft != null;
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
        // sent every loop: the SDK skips repeats by itself, and sends again after a hub lost power for a moment
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        if (backLeft != null) backLeft.setPower(bl);
        if (backRight != null) backRight.setPower(br);
    }

    @Override
    public void readVelocities(double[] out) {
        out[FRONT_LEFT] = frontLeft.getVelocity();
        out[FRONT_RIGHT] = frontRight.getVelocity();
        out[BACK_LEFT] = backLeft != null ? backLeft.getVelocity() : 0;
        out[BACK_RIGHT] = backRight != null ? backRight.getVelocity() : 0;
        for (int i = 0; i < hubs.length; i++) out[i] = hubs[i].orNaN(out[i]);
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
