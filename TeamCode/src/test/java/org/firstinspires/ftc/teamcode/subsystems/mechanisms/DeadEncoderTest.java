package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/**
 * The Lift, the Arm, and the Turret when the motor pushes but the encoder does not count: the power goes off and stays
 * off, and the mechanism says why. And what must keep working: a heavy, a slow, or a holding mechanism. The mechanism
 * here is a simple made-up one: its speed follows the volts left after gravity and friction.
 */
public class DeadEncoderTest {
    private static final double DT = 0.02;
    private static final double BATTERY = 12;

    private final ExampleConstants constants = new ExampleConstants();
    private TestClock clock;
    private Mechanism real;

    /** What the mechanism really does, whether or not the encoder reports it. Units: inches or degrees. */
    private static final class Mechanism implements Lift.LiftIO, Arm.ArmIO, Turret.TurretIO {
        final double ticksPerUnit;
        /** Volts per unit per second, volts against gravity, and friction volts. */
        double kv;
        double gravity;
        double friction = 0.1;
        double max = 1000;
        double position;
        double speed;
        double volts;
        double encoder;
        boolean encoderDead;
        boolean switchBroken;
        boolean jammed;

        Mechanism(double ticksPerUnit, double kv, double gravity) {
            this.ticksPerUnit = ticksPerUnit;
            this.kv = kv;
            this.gravity = gravity;
        }

        void step() {
            double push = volts - gravity;
            double wanted = Math.abs(push) <= friction ? 0 : (push - Math.signum(push) * friction) / kv;
            speed += (wanted - speed) * 0.3; // it needs a moment to get up to speed
            if (jammed) speed = 0;
            double before = position;
            position = Math.max(0, Math.min(max, position + speed * DT));
            if (position == 0 || position == max) speed = 0;
            if (!encoderDead) encoder += (position - before) * ticksPerUnit;
        }

        @Override
        public double positionTicks() {
            return Math.floor(encoder);
        }

        @Override
        public double velocityTicksPerSec() {
            return encoderDead ? 0 : speed * ticksPerUnit;
        }

        @Override
        public boolean limitPressed() {
            return position <= 0 && !switchBroken;
        }

        @Override
        public double batteryVolts() {
            return BATTERY;
        }

        @Override
        public void setPower(double power) {
            volts = power * BATTERY;
        }

        @Override
        public void updateInputs(Arm.ArmInputs inputs) {
            inputs.positionTicks = positionTicks();
            inputs.velocityTicks = velocityTicksPerSec();
            inputs.batteryVolts = BATTERY;
            inputs.limitPressed = limitPressed();
        }

        @Override
        public void setVolts(double v) {
            volts = v;
        }
    }

    @Before
    public void setUp() {
        constants.install();
        clock = new TestClock().install();
        forgetZeros();
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.TICKS_PER_IN = 114.4;
        RobotConstants.Mechanisms.Lift.MAX_POWER = 0.8;
        RobotConstants.Mechanisms.Lift.MAX_IN = 25;
        RobotConstants.Mechanisms.Lift.SCORE_IN = 22;
        RobotConstants.Mechanisms.Lift.INTAKE_IN = 1;
        RobotConstants.Mechanisms.Lift.STOW_IN = 0.5;
        RobotConstants.Mechanisms.Lift.KG = 0.6;
        RobotConstants.Mechanisms.Lift.KP = 0.8;
        RobotConstants.Mechanisms.Lift.KV = 0.3;
        RobotConstants.Mechanisms.Lift.TOLERANCE_IN = 0.5;
        RobotConstants.Mechanisms.Lift.HOME_TIMEOUT_S = 5;
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = false;
    }

    @After
    public void tearDown() {
        forgetZeros();
        TestClock.uninstall();
        constants.restore();
    }

    private static void forgetZeros() {
        Lift.forgetZero();
        Arm.forgetZero();
        Turret.forgetZero();
    }

    private void run(Lift lift, double seconds) {
        for (double t = 0; t < seconds; t += DT) {
            clock.advance(DT);
            lift.update();
            real.step();
        }
    }

    private void run(Arm arm, double seconds) {
        for (double t = 0; t < seconds; t += DT) {
            clock.advance(DT);
            arm.update();
            real.step();
        }
    }

    /** The template's example lift, homed; {@code gravity} is what it really weighs in volts. */
    private Lift lift(double kv, double gravity) {
        real = new Mechanism(RobotConstants.Mechanisms.Lift.TICKS_PER_IN, kv, gravity);
        Lift lift = new Lift(real);
        run(lift, 0.1);
        assertTrue(lift.isHomed());
        return lift;
    }

    private void assertSwitchedOff(Lift lift) {
        assertEquals("no power", 0, real.volts, 0);
        assertNotNull(lift.problem());
        assertTrue(lift.problem(), lift.problem().contains("encoder"));
        assertFalse("nobody knows the height", lift.isHomed());
        assertFalse(lift.atTarget());
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 5);
        assertEquals("it stays off", 0, real.volts, 0);
    }

    // ------------------------------------------------------------------------------------------------ dead encoders

    @Test
    public void aLiftWhoseEncoderNeverCountsStopsEarly() {
        Lift lift = lift(0.3, 0.6);
        real.encoderDead = true;
        lift.goTo(Lift.Setpoint.SCORE);
        double highest = 0;
        for (int i = 0; i < 100; i++) {
            run(lift, DT);
            highest = Math.max(highest, real.position);
        }
        assertSwitchedOff(lift);
        assertTrue("it stopped well below the 22 in it was sent to, at " + highest, highest < 8);
    }

    @Test
    public void aLiftWhoseEncoderDropsOutOnTheWayStops() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 0.4);
        assertNull(lift.problem());
        double at = real.position;
        assertTrue(at > 2);
        real.encoderDead = true;
        run(lift, 1);
        assertSwitchedOff(lift);
        assertTrue("it went on for " + (real.position - at), real.position - at < 12);
    }

    @Test
    public void aSmallMoveWithADeadEncoderStopsToo() {
        Lift lift = lift(0.3, 0.6);
        real.encoderDead = true;
        lift.goTo(Lift.Setpoint.INTAKE); // 1 in
        run(lift, 4);
        assertSwitchedOff(lift);
    }

    @Test
    public void aJammedLiftStops() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 0.4);
        real.jammed = true;
        run(lift, 1.5);
        assertSwitchedOff(lift);
    }

    /** With a dead encoder and no switch, homing would take any height as zero, so the message says what to do first. */
    @Test
    public void withoutASwitchTheMessageSaysToLowerItFirst() {
        assertFalse(EncoderWatch.message("Lift", true).contains("BEFORE you home it again"));
        forgetZeros();
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = false;
        real = new Mechanism(RobotConstants.Mechanisms.Lift.TICKS_PER_IN, 0.3, 0.6);
        real.encoderDead = true;
        real.position = 10;
        Lift lift = new Lift(real);
        run(lift, 1);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 3);
        assertEquals("the wrong zero is noticed on the first move", 0, real.volts, 0);
        assertTrue(lift.problem(), lift.problem().contains("BEFORE you home it again, move it all the way down"));
    }

    @Test
    public void aRepairedLiftWorksAgainAfterRehome() {
        Lift lift = lift(0.3, 0.6);
        real.encoderDead = true;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 2);
        assertNotNull(lift.problem());
        real.encoderDead = false;
        lift.rehome();
        assertNull(lift.problem());
        run(lift, 10);
        assertTrue(lift.atTarget());
        assertEquals(22, real.position, 1);
    }

    @Test
    public void anArmWhoseEncoderNeverCountsStops() {
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        real.encoderDead = true;
        Arm arm = new Arm(real);
        run(arm, 1);
        assertTrue("without a switch a dead encoder looks like the bottom stop", arm.isHomed());
        arm.goTo(Arm.Setpoint.SCORE);
        run(arm, 3);
        assertEquals(0, real.volts, 0);
        assertNotNull(arm.problem());
        assertFalse(arm.isHomed());
        assertTrue("before it swung all the way: " + real.position, real.position < 90);
    }

    @Test
    public void aTurretWhoseEncoderNeverCountsStops() {
        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.01, 0);
        real.position = 500; // free to turn both ways
        real.encoderDead = true;
        Turret turret = new Turret(real);
        turret.aim(60);
        for (int i = 0; i < 200; i++) {
            clock.advance(DT);
            turret.update();
            real.step();
        }
        assertEquals(0, real.volts, 0);
        assertNotNull(turret.problem());
        assertFalse(turret.atTarget());
    }

    // ------------------------------------------------------------------------------------------------ homing

    @Test
    public void homingStopsWhenNeitherTheEncoderNorTheSwitchAnswers() {
        real = new Mechanism(RobotConstants.Mechanisms.Lift.TICKS_PER_IN, 0.3, 0.6);
        real.switchBroken = true; // it already rests on the bottom
        Lift lift = new Lift(real);
        run(lift, 0.5);
        assertTrue("homing pushes down", real.volts < 0);
        run(lift, 0.7);
        assertEquals("long before the 5 s timeout", 0, real.volts, 0);
        assertTrue(lift.homingFailed());
        assertTrue(lift.problem(), lift.problem().contains("limit switch"));
    }

    // ------------------------------------------------------------------------------------------------ no false alarm

    @Test
    public void healthyLiftsAreNeverSwitchedOff() {
        double[][] lifts = {
                {0.3, 0.6},  // as the gains expect
                {1.5, 0.6},  // five times slower
                {0.3, 2.8},  // much heavier than KG says: it hangs below its goal
                {1.0, 2.8},  // slow and heavy
                {0.3, 0.0},  // a spring carries it
        };
        for (double[] l : lifts) {
            forgetZeros();
            Lift lift = lift(l[0], l[1]);
            String name = "kV " + l[0] + ", gravity " + l[1];
            for (Lift.Setpoint s : new Lift.Setpoint[]{Lift.Setpoint.SCORE, Lift.Setpoint.INTAKE,
                    Lift.Setpoint.SCORE, Lift.Setpoint.STOW}) {
                lift.goTo(s);
                run(lift, 20);
                assertNull(name + " to " + s + " at " + real.position, lift.problem());
            }
        }
    }

    @Test
    public void gravityHoldKeepsWorking() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 120);
        assertNull(lift.problem());
        assertTrue(lift.atTarget());
        assertTrue("the gravity volts stay on", real.volts > 0.3);
        assertEquals(22, real.position, 1);
    }

    @Test
    public void aRaisedLiftFromTheAutoIsNotSwitchedOffInTeleOp() {
        Lift auto = lift(0.3, 2.8);
        auto.goTo(Lift.Setpoint.SCORE);
        run(auto, 5);
        Lift teleOp = new Lift(real);
        assertTrue(teleOp.isHomed());
        teleOp.goTo(Lift.Setpoint.SCORE);
        run(teleOp, 20);
        assertNull(teleOp.problem());
    }
}
