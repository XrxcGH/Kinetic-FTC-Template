package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.sim.physics.ArmPlant;
import com.kinetic.sim.physics.SimMotor;
import com.kinetic.testkit.KineticSimHardware;
import com.kinetic.testkit.SteppedRunner;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/**
 * The Arm on simulated hardware, with the Kinetic testkit ({@code TeamCode/libs/kinetic-testkit.jar}): the real
 * {@link Arm} runs on {@link SimArmIO}, which reads and drives the testkit's simulated {@code DcMotorEx} and
 * {@code VoltageSensor} the way {@link Arm.ArmIOHardware} does on the robot, and a simulated arm answers (Kinetic's
 * {@code ArmPlant}: mass, gravity, hard stops, the battery, and a motor from Kinetic's motor catalog). Each loop runs
 * {@code arm.update()}, then 20 ms of physics, with simulated time as Kinetic's clock.
 *
 * <p>The arm here is made up for the test (a light arm on a goBILDA 117 RPM motor, no extra gearing). Its feedforward
 * gains come from the simulated arm's own physics, the values Kinetic's Characterize step measures on a real arm. kP is
 * raised from the template's starting value so the gearbox friction (kS) cannot hold the arm outside its tolerance
 * (kS / kP under TOLERANCE_DEG), as tuning a real arm would. Change the plant to match your arm, or copy this test for
 * another mechanism.
 */
public class ArmSimTest {
    private static final double LOOP_S = 0.02;
    /** The made-up arm: mass (kg) and pivot to center of mass (m). */
    private static final double MASS_KG = 0.3;
    private static final double COM_M = 0.16;
    /** Where the test starts the arm: this many degrees above its bottom stop. */
    private static final double START_DEG = 40;
    /** kP for this arm (V/deg): kS / kP is well inside the tolerance. */
    private static final double KP = 0.2;

    /** The arm's IO on the testkit's devices: the same reads and writes as {@link Arm.ArmIOHardware}, no switch. */
    static final class SimArmIO implements Arm.ArmIO {
        private final DcMotorEx motor;
        private final VoltageSensor hub;
        private double batteryVolts = Double.NaN;
        private double motorVolts;

        SimArmIO(KineticSimHardware hw) {
            motor = hw.get(DcMotorEx.class, RobotConstants.Hardware.ARM);
            motor.setDirection(RobotConstants.Mechanisms.Arm.DIRECTION);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            hub = hw.get(VoltageSensor.class, KineticSimHardware.HUB);
        }

        @Override
        public void updateInputs(Arm.ArmInputs inputs) {
            inputs.positionTicks = motor.getCurrentPosition();
            inputs.velocityTicks = motor.getVelocity();
            batteryVolts = hub.getVoltage();
            inputs.batteryVolts = batteryVolts;
            inputs.limitPressed = false;
            inputs.motorVolts = motorVolts;
        }

        @Override
        public void setVolts(double volts) {
            double batt = MechanismBattery.orNominal(batteryVolts);
            double power = MechanismBattery.clamp(volts / batt, 1);
            motorVolts = power * batt;
            motor.setPower(power);
        }
    }

    private boolean hasLimit;
    private DcMotorSimple.Direction direction;
    private double ticksPerDeg, ks, kg, kv, ka, kp, scoreDeg;

    private KineticSimHardware hw;
    private ArmPlant plant;
    private SteppedRunner run;

    @Before
    public void setUp() {
        hasLimit = RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH;
        direction = RobotConstants.Mechanisms.Arm.DIRECTION;
        ticksPerDeg = RobotConstants.Mechanisms.Arm.TICKS_PER_DEG;
        ks = RobotConstants.Mechanisms.Arm.KS;
        kg = RobotConstants.Mechanisms.Arm.KG;
        kv = RobotConstants.Mechanisms.Arm.KV;
        ka = RobotConstants.Mechanisms.Arm.KA;
        kp = RobotConstants.Mechanisms.Arm.KP;
        scoreDeg = RobotConstants.Mechanisms.Arm.SCORE_DEG;
        Arm.forgetZero();

        hw = new KineticSimHardware();
        SimMotor motor = hw.motor(RobotConstants.Hardware.ARM, "gobilda-5203-117");
        // the plant measures from level (0 rad points straight out); the Arm measures up from its bottom stop
        double level = RobotConstants.Mechanisms.Arm.HORIZONTAL_DEG;
        double bottom = Math.toRadians(-level);
        double top = Math.toRadians(RobotConstants.Mechanisms.Arm.MAX_DEG - level + 10);
        plant = hw.plant(new ArmPlant(MASS_KG, COM_M, bottom, top, Math.toRadians(START_DEG - level), motor));

        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = false; // homes on the stall at the bottom stop
        RobotConstants.Mechanisms.Arm.DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Mechanisms.Arm.TICKS_PER_DEG = plant.countsPerUnit(0) * Math.PI / 180;
        RobotConstants.Mechanisms.Arm.KS = plant.staticFrictionVolts();
        RobotConstants.Mechanisms.Arm.KG = plant.gravityHoldVolts();
        RobotConstants.Mechanisms.Arm.KV = Math.toRadians(1) / motor.motor().kvRadPerSecPerVolt;
        RobotConstants.Mechanisms.Arm.KA = 0;
        RobotConstants.Mechanisms.Arm.KP = KP;

        run = new SteppedRunner(hw, LOOP_S).install();
    }

    @After
    public void tearDown() {
        SteppedRunner.uninstall();
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = hasLimit;
        RobotConstants.Mechanisms.Arm.DIRECTION = direction;
        RobotConstants.Mechanisms.Arm.TICKS_PER_DEG = ticksPerDeg;
        RobotConstants.Mechanisms.Arm.KS = ks;
        RobotConstants.Mechanisms.Arm.KG = kg;
        RobotConstants.Mechanisms.Arm.KV = kv;
        RobotConstants.Mechanisms.Arm.KA = ka;
        RobotConstants.Mechanisms.Arm.KP = kp;
        RobotConstants.Mechanisms.Arm.SCORE_DEG = scoreDeg;
        Arm.forgetZero();
    }

    /** The simulated arm's true angle in the Arm's degrees (up from the bottom stop). */
    private double trueDeg() {
        return plant.angleDeg() + RobotConstants.Mechanisms.Arm.HORIZONTAL_DEG;
    }

    private Arm homedArm() {
        final Arm arm = new Arm(new SimArmIO(hw));
        assertTrue("the arm homes within 3 s", run.runUntil(arm::isHomed, 3, arm::update));
        return arm;
    }

    @Test
    public void homesOnItsBottomStop() {
        Arm arm = homedArm();
        assertTrue("homing drove the arm down onto its stop", plant.atLowerStop());
        run.step(arm::update);
        assertEquals("zero is the bottom stop", 0, arm.position(), 0.5);
    }

    @Test
    public void reachesAndHoldsTheScoreAngle() {
        final Arm arm = homedArm();
        arm.goTo(Arm.Setpoint.SCORE);
        assertTrue("the arm reaches SCORE within 5 s", run.runUntil(arm::atTarget, 5, arm::update));
        double tolerance = RobotConstants.Mechanisms.Arm.TOLERANCE_DEG;
        assertEquals(RobotConstants.Mechanisms.Arm.SCORE_DEG, trueDeg(), tolerance + 0.5);
        run.run(1.0, arm::update);
        assertEquals("it holds against gravity", RobotConstants.Mechanisms.Arm.SCORE_DEG, trueDeg(), tolerance + 0.5);
    }

    @Test
    public void readsTheBatteryAndNeverPassesMaxPower() {
        final Arm arm = homedArm();
        arm.goTo(Arm.Setpoint.SCORE);
        double max = RobotConstants.Mechanisms.Arm.MAX_POWER;
        for (int i = 0; i < 150; i++) {
            run.step(arm::update);
            double power = hw.appliedPower(RobotConstants.Hardware.ARM);
            assertTrue("power " + power + " is within MAX_POWER", Math.abs(power) <= max + 1e-9);
        }
        double volts = arm.inputs().batteryVolts;
        assertTrue("the arm read the simulated battery (" + volts + " V)", volts > 10 && volts <= 13.5);
    }
}
