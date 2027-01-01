// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.Kinetic;
import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticMechanismView;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * A roller intake run open loop by one motor or by two continuous-rotation servos ({@code USE_SERVOS}), with an
 * optional distance sensor that tells when it holds a game piece. Every number comes from
 * {@code RobotConstants.Mechanisms.Intake} (configuration names from {@code RobotConstants.Hardware}).
 *
 * <pre>
 *   Intake intake = new Intake(hardwareMap);  // once, at INIT (Robot builds it when Intake.ENABLED is true)
 *   intake.run(Intake.Setpoint.IN);           // pull game pieces in (it switches to HOLD once the sensor sees one)
 *   intake.update();                          // every loop
 * </pre>
 *
 * <p>Setpoints are powers: {@code IN_POWER} pulls game pieces in, {@code OUT_POWER} (negative) pushes them out, and
 * {@code HOLD_POWER} keeps a held piece in place. With a sensor ({@code HAS_SENSOR}), IN switches to HOLD by itself
 * once a piece is closer than {@code SENSOR_DISTANCE_CM}. The powers are read every loop (tunable live).
 *
 * <p>Control: Kinetic's {@link KineticMechanismControl} (type ROLLER) in open-loop power mode, which clamps the power
 * to {@code MAX_POWER} and publishes "Intake/..." (Output and AppliedVolts) for the app's graphs; the drawing is
 * "Intake/State" ({@link KineticMechanismView}). The hardware is behind {@link IntakeIO}, so unit tests drive this
 * class with a fake.
 */
public class Intake {
    /** The Kinetic topic group and mechanism name. */
    public static final String NAME = "Intake";

    /** The named roller powers; each reads its value from {@code RobotConstants.Mechanisms.Intake} when used. */
    public enum Setpoint {
        IN, OUT, HOLD;

        /** This roller power from -1 to 1, from RobotConstants (tunable live). */
        public double power() {
            switch (this) {
                case IN:
                    return RobotConstants.Mechanisms.Intake.IN_POWER;
                case OUT:
                    return RobotConstants.Mechanisms.Intake.OUT_POWER;
                case HOLD:
                default:
                    return RobotConstants.Mechanisms.Intake.HOLD_POWER;
            }
        }
    }

    /** The intake's hardware: the rollers, the piece sensor, and the battery. */
    public interface IntakeIO {
        /** Sets the roller power, from -1 to 1 (positive pulls game pieces in). */
        void setPower(double power);

        /** The piece sensor's distance in centimeters, or NaN with no sensor or no reading. */
        double pieceDistanceCm();

        /** The battery voltage, or NaN with no reading. */
        double batteryVolts();
    }

    /** The intake's motor or servos, sensor, and battery on the robot. Throws if a configured name is missing. */
    public static final class IntakeIOHardware implements IntakeIO {
        private final DcMotorEx motor;
        private final CRServo left;
        private final CRServo right;
        private final DistanceSensor sensor;
        private final MechanismBattery battery;

        /** Finds and sets up the intake's devices from RobotConstants. */
        public IntakeIOHardware(HardwareMap hardwareMap) {
            if (RobotConstants.Mechanisms.Intake.USE_SERVOS) {
                motor = null;
                left = hardwareMap.get(CRServo.class, RobotConstants.Hardware.INTAKE_SERVO_LEFT);
                left.setDirection(RobotConstants.Mechanisms.Intake.LEFT_SERVO_DIRECTION);
                right = hardwareMap.get(CRServo.class, RobotConstants.Hardware.INTAKE_SERVO_RIGHT);
                right.setDirection(RobotConstants.Mechanisms.Intake.RIGHT_SERVO_DIRECTION);
            } else {
                left = null;
                right = null;
                motor = hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.INTAKE);
                motor.setDirection(RobotConstants.Mechanisms.Intake.DIRECTION);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            sensor = RobotConstants.Mechanisms.Intake.HAS_SENSOR
                    ? hardwareMap.get(DistanceSensor.class, RobotConstants.Hardware.INTAKE_SENSOR)
                    : null;
            battery = new MechanismBattery(hardwareMap);
        }

        @Override
        public void setPower(double power) {
            // sent every loop: the SDK skips repeats by itself, and sends again after a hub lost power for a moment
            if (motor != null) {
                motor.setPower(power);
            } else {
                left.setPower(power);
                right.setPower(power);
            }
        }

        @Override
        public double pieceDistanceCm() {
            return sensor == null ? Double.NaN : sensor.getDistance(DistanceUnit.CM);
        }

        @Override
        public double batteryVolts() {
            return battery.volts();
        }
    }

    // ------------------------------------------------------------------------------------------------ drawing

    /** Size of the square drawing canvas in inches. */
    private static final double DRAW_SIZE_IN = 8;
    /** Drawn roller radius in inches. */
    private static final double DRAW_RADIUS_IN = 2;

    // ------------------------------------------------------------------------------------------------ state

    private final IntakeIO io;
    private final KineticMechanismControl control;
    private final KineticMechanismView view;
    private final KineticMechanismView.Wheel rollers;
    private Setpoint setpoint;
    /**
     * The robot waits for the distance sensor each time it is read, about 20 to 40 ms in our simulation. So it is read only
     * this often (seconds). Larger: the intake holds a piece later. Smaller: more slow loops.
     */
    static final double READ_EVERY_S = 0.1;
    private double readAtS = Double.NaN;
    private boolean hasPiece;
    /** The next reading is the first one of a new IN: it may still see the last piece on its way out. */
    private boolean firstReading;
    /** When run(IN) was called last (seconds). */
    private double lastInS = Double.NEGATIVE_INFINITY;
    /** An intake that holds, and gets IN again within this time (seconds), still has the same IN: your code repeats it. */
    private static final double SAME_IN_S = 0.5;
    private double power;

    /** The intake on the robot (Robot builds it only when {@code Intake.ENABLED} is true). */
    public Intake(HardwareMap hardwareMap) {
        this(new IntakeIOHardware(hardwareMap));
    }

    /** The intake on any {@link IntakeIO} (tests use a fake). */
    public Intake(IntakeIO io) {
        if (io == null) throw new IllegalArgumentException("Intake needs an IntakeIO");
        this.io = io;
        control = new KineticMechanismControl(NAME, KineticMechanismControl.Type.ROLLER)
                .maxPower(RobotConstants.Mechanisms.Intake.MAX_POWER); // open loop: no encoder is read
        view = Kinetic.mechanismView(NAME, DRAW_SIZE_IN, DRAW_SIZE_IN);
        rollers = view.root("Axle", DRAW_SIZE_IN / 2, DRAW_SIZE_IN / 2).wheel("Rollers", DRAW_RADIUS_IN);
    }

    // ------------------------------------------------------------------------------------------------ commands

    /**
     * Runs the rollers at a named power. update() sends it. In STOW, the Superstructure stops a HOLD when the
     * sensor saw no piece for about 0.5 seconds.
     */
    public void run(Setpoint s) {
        double now = KineticCommands.nowS();
        if (s == Setpoint.IN && setpoint == Setpoint.HOLD && hasPiece && now - lastInS < SAME_IN_S) {
            lastInS = now; // the same IN, and the piece is still there: no extra reading, because the robot waits for each
            return;
        }
        if (s == Setpoint.IN && setpoint != Setpoint.IN) {
            readAtS = Double.NaN; // read now: the last piece may have left
            firstReading = setpoint != Setpoint.HOLD || now - lastInS >= SAME_IN_S;
        }
        if (s == Setpoint.IN) lastInS = now;
        setpoint = s;
    }

    /**
     * Stops the rollers now. In STOW with a piece at the sensor, the Superstructure starts to hold again in the next loop.
     * To keep the rollers off, go to IDLE.
     */
    public void stop() {
        setpoint = null;
        control.stop();
        send(0);
    }

    /**
     * For autos: runs the rollers and finishes when the job is done (register it with KineticNamedCommands). IN
     * finishes once a game piece is held and OUT once none is; without a sensor, and for HOLD, it finishes at once.
     */
    public KineticCommand command(final Setpoint s) {
        return new KineticCommand() {
            @Override
            public void initialize() {
                run(s);
            }

            @Override
            public void execute() {
                // the OpMode loop calls update()
            }

            @Override
            public boolean isFinished() {
                return done(s);
            }

            @Override
            public void end(boolean interrupted) {
                // the rollers keep running (IN has already switched to HOLD; call stop() after OUT)
            }
        };
    }

    /** True when the job of {@code s} is done (see {@link #command(Setpoint)}). */
    public boolean done(Setpoint s) {
        if (!RobotConstants.Mechanisms.Intake.HAS_SENSOR) return true;
        if (s == Setpoint.IN) return hasPiece && setpoint != Setpoint.IN; // update() switched to HOLD
        if (s == Setpoint.OUT) return !hasPiece;
        return true;
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /** Reads the piece sensor, switches IN to HOLD once a piece is held, and sends the roller power. Every loop. */
    public void update() {
        double now = KineticCommands.nowS();
        if (!RobotConstants.Mechanisms.Intake.HAS_SENSOR) {
            hasPiece = false;
        } else if (!(Math.abs(now - readAtS) < READ_EVERY_S)) {
            readAtS = now;
            hasPiece = io.pieceDistanceCm() < RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM; // NaN reads as no piece
            if (setpoint == Setpoint.IN && hasPiece && !firstReading) setpoint = Setpoint.HOLD;
            firstReading = false;
        }
        double want = setpoint == null ? 0 : setpoint.power();
        if (setpoint == null) control.stop();
        else control.power(want);
        send(control.update(0, 0, io.batteryVolts()));
        rollers.speed(power).targetSpeed(want);
        view.send();
    }

    private void send(double p) {
        power = p;
        io.setPower(p);
    }

    // ------------------------------------------------------------------------------------------------ readouts

    /** True when the sensor saw a game piece when it was read last (always false without a sensor). */
    public boolean hasPiece() {
        return hasPiece;
    }

    /** The named power running now, or null when stopped. */
    public Setpoint setpoint() {
        return setpoint;
    }

    /** The power last sent to the rollers (after the {@code MAX_POWER} clamp). */
    public double power() {
        return power;
    }

    /** The controller, for its readouts. */
    public KineticMechanismControl control() {
        return control;
    }
}
