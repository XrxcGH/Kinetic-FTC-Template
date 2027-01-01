// SPDX-License-Identifier: Apache-2.0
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
    /** After this long (seconds) the three tries did not help, and the motor is off. Until then it only holds the weight. */
    private static final double OFF_AFTER_S = 5;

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
        /** One of the encoder's two signal wires is broken: the count only goes one up and one down again. */
        boolean wireBroken;
        boolean encoderDead;
        boolean encoderBackward;
        boolean switchStuck;
        boolean switchBroken;
        boolean jammed;
        /** How long a loop takes (seconds). */
        double dt = DT;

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
            position = Math.max(0, Math.min(max, position + speed * dt));
            if (position == 0 || position == max) speed = 0;
            if (!encoderDead) encoder += (encoderBackward ? -1 : 1) * (position - before) * ticksPerUnit;
        }

        @Override
        public double positionTicks() {
            return wireBroken ? Math.abs(Math.floor(encoder)) % 2 : Math.floor(encoder);
        }

        @Override
        public double velocityTicksPerSec() {
            return encoderDead ? 0 : (encoderBackward ? -1 : 1) * speed * ticksPerUnit;
        }

        @Override
        public boolean limitPressed() {
            return switchStuck || position <= 0 && !switchBroken;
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
        for (double t = 0; t < seconds; t += real.dt) {
            clock.advance(real.dt);
            lift.update();
            real.step();
        }
    }

    private void run(Arm arm, double seconds) {
        for (double t = 0; t < seconds; t += real.dt) {
            clock.advance(real.dt);
            arm.update();
            real.step();
        }
    }

    private void run(Turret turret, double seconds) {
        for (double t = 0; t < seconds; t += real.dt) {
            clock.advance(real.dt);
            turret.update();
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

    /** One broken signal wire: a count that only shakes pays for nothing, so the push ends before the top. */
    @Test
    public void aCountThatShakesWhileItMovesIsADeadEncoder() {
        for (double from = 10; from <= 60; from += 5) {
            for (int n = 0; n < 4; n++) {
                int kind = n % 2;
                double loop = n < 2 ? DT : 0.05;
                forgetZeros();
                real = new Mechanism(kind == 0 ? RobotConstants.Mechanisms.Lift.TICKS_PER_IN : RobotConstants.Mechanisms.Arm.TICKS_PER_DEG,
                        kind == 0 ? 0.3 : 0.02, kind == 0 ? 0.6 : 0.3);
                Lift lift = kind == 0 ? new Lift(real) : null;
                Arm arm = kind == 0 ? null : new Arm(real);
                real.dt = loop;
                double start = kind == 0 ? from / 5 : from;
                for (double t = 0; t < 30; t += loop) {
                    if (t < 4 && lift != null) lift.goTo(start);
                    else if (t < 4) arm.goTo(start);
                    else if (lift != null) lift.goTo(22.0);
                    else arm.goTo(120);
                    if (t >= 4) real.wireBroken = true;
                    if (lift != null) lift.update();
                    else arm.update();
                    real.step();
                    clock.advance(loop);
                }
                assertTrue(loop + " s, " + kind + " from " + start + " to " + real.position, real.position < (kind == 0 ? 22 : 120));
            }
        }
    }

    /**
     * The hub starts again at any moment of one failed read, and its motor is off from then on, so the arm sinks and the count
     * runs from 0. Then the Arm must not believe that count, at rest and in a move, with fast and with slow loops.
     */
    @Test
    public void aRestartInOneFailedReadNeverLeavesAWrongZero() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        for (double loop : new double[]{0.02, 0.1}) {
            for (double read : new double[]{0.1, 0.14, 0.26, 0.4}) {
                for (int moment = 0; moment <= 2; moment++) {
                    for (double from = 9; from <= 171; from += 18) {
                        for (int moves = 0; moves < 2; moves++) {
                            restartInOneRead(loop, read, moment * read / 2, from, moves == 1);
                        }
                    }
                }
            }
        }
    }

    /** The same for a heavy lift: it sinks faster than a light one, so a count farther from 0 is doubted too. */
    @Test
    public void aHeavyLiftSinksFarInOneFailedRead() {
        RobotConstants.Mechanisms.Lift.KG = 3;
        Lift lift = lift(0.3, 3);
        real.encoder -= 1200; // the hub counted before, so its count at the bottom is not 0
        lift.rehome();
        run(lift, 5);
        lift.goTo(20);
        run(lift, 5);
        real.volts = 0;
        real.encoder = 0;
        for (double t = 0; t < 0.4; t += DT) real.step();
        clock.advance(0.4);
        double count = real.encoder;
        real.encoder = Double.NaN;
        lift.update();
        real.encoder = count;
        clock.advance(DT);
        lift.update();
        assertFalse("it sank to " + count, lift.isHomed());
    }

    private void restartInOneRead(double loop, double read, double moment, double from, boolean moves) {
        String name = "loops " + loop + ", read " + read + ", restart at " + moment + ", from " + from + ", moves " + moves;
        forgetZeros();
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        Arm arm = new Arm(real);
        loops(arm, (int) (0.2 / loop), loop);
        arm.goTo(from);
        loops(arm, (int) (4 / loop), loop);
        assertEquals(name, from, real.position, 6);
        if (moves) {
            arm.goTo(from < 90 ? 170 : 10);
            loops(arm, (int) (0.3 / loop), loop);
        }
        fall(moment);
        real.volts = 0;
        real.encoder = 0; // it counts from 0 again
        fall(read - moment);
        clock.advance(read);
        double count = real.encoder;
        real.encoder = Double.NaN;
        arm.update();
        real.encoder = count;
        fall(loop);
        clock.advance(loop);
        for (int i = 0; i < 1 / loop && arm.isHomed() && arm.problem() == null; i++) {
            arm.update();
            if (arm.isHomed() && real.volts != 0) assertEquals(name, real.position, arm.position(), 5);
            fall(loop);
            clock.advance(loop);
        }
    }

    /** The arm weighs most when it is level. */
    private void fall(double seconds) {
        for (double t = 0; t < seconds - DT / 2; t += DT) {
            real.gravity = 0.9 * Math.cos(Math.toRadians(real.position - 30));
            real.step();
        }
    }

    private void loops(Arm arm, int loops, double seconds) {
        for (int i = 0; i < loops; i++) {
            arm.update();
            fall(seconds);
            clock.advance(seconds);
        }
    }

    // ------------------------------------------------------------------------------------------------ dead encoders

    @Test
    public void aLiftWhoseEncoderNeverCountsStopsEarly() {
        Lift lift = lift(0.3, 0.6);
        real.encoderDead = true;
        lift.goTo(Lift.Setpoint.SCORE);
        double highest = 0;
        for (int i = 0; i < 300; i++) {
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
        run(lift, OFF_AFTER_S);
        assertSwitchedOff(lift);
        assertTrue("it went on for " + (real.position - at), real.position - at < 12);
    }

    @Test
    public void aSmallMoveWithADeadEncoderStopsToo() {
        Lift lift = lift(0.3, 0.6);
        real.encoderDead = true;
        lift.goTo(Lift.Setpoint.INTAKE); // 1 in
        run(lift, OFF_AFTER_S);
        assertSwitchedOff(lift);
    }

    /**
     * Friction can stop a healthy mechanism against a weak push, so that alone does not switch it off. Only a lift or an arm
     * that just homed is switched off, because it still rests on its stop.
     */
    @Test
    public void aWeakPushSwitchesOnlyAMechanismOffThatJustHomed() {
        for (int homed = 0; homed < 2; homed++) {
            forgetZeros();
            Lift lift = lift(0.3, 0.6);
            if (homed == 0) lift = new Lift(real); // the next OpMode, with the zero of the last one
            real.encoderDead = true;
            lift.goTo(1);
            run(lift, 20);
            assertEquals(homed == 1, lift.problem() != null);

            RobotConstants.Mechanisms.Arm.KG = 0; // the arm here weighs nothing
            real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
            Arm arm = new Arm(real);
            run(arm, 1);
            assertTrue(arm.isHomed());
            if (homed == 0) arm = new Arm(real);
            real.encoderDead = true;
            arm.goTo(20);
            run(arm, 20);
            assertEquals(homed == 1, arm.problem() != null);
        }
        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.01, 0);
        real.position = 500; // free to turn both ways
        new Turret(real).update();
        Turret turret = new Turret(real);
        real.encoderDead = true;
        turret.aim(15);
        run(turret, 20);
        assertNull(turret.problem());
        assertNotNull(turret.notice());
    }

    @Test
    public void aJammedLiftStops() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 0.4);
        real.jammed = true;
        run(lift, OFF_AFTER_S);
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
        run(lift, OFF_AFTER_S);
        assertEquals("the wrong zero is noticed on the first move", 0, real.volts, 0);
        assertTrue(lift.problem(), lift.problem().contains("BEFORE you home it again, move it all the way down"));
    }

    @Test
    public void aRepairedLiftWorksAgainAfterRehome() {
        Lift lift = lift(0.3, 0.6);
        real.encoderDead = true;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, OFF_AFTER_S);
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
        RobotConstants.Mechanisms.Arm.KG = 0; // the arm here weighs nothing
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        real.encoderDead = true;
        Arm arm = new Arm(real);
        run(arm, 1);
        assertTrue("without a switch a dead encoder looks like the bottom stop", arm.isHomed());
        arm.goTo(Arm.Setpoint.SCORE);
        run(arm, OFF_AFTER_S);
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
        for (int i = 0; i < 300; i++) {
            clock.advance(DT);
            turret.update();
            real.step();
        }
        assertEquals(0, real.volts, 0);
        assertNotNull(turret.problem());
        assertFalse(turret.atTarget());
    }

    @Test
    public void encodersThatCountBackwardAreNamedEarly() {
        Lift lift = lift(0.3, 0.6);
        real.encoderBackward = true;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 1);
        assertTrue(lift.problem(), lift.problem().contains("counts the wrong way"));
        assertTrue("at " + real.position, real.position < 5);

        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        RobotConstants.Mechanisms.Arm.KG = 0; // the arm here weighs nothing
        Arm arm = new Arm(real);
        run(arm, 1);
        assertTrue(arm.isHomed());
        real.encoderBackward = true;
        arm.goTo(90);
        run(arm, 2);
        assertEquals(0, real.volts, 0);
        assertTrue(arm.problem(), arm.problem().contains("counts the wrong way"));
        assertTrue("it moved to " + real.position, real.position < 45);

        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.01, 0);
        real.position = 500;
        real.encoderBackward = true;
        Turret turret = new Turret(real);
        turret.aim(60);
        run(turret, 2);
        assertEquals(0, real.volts, 0);
        assertTrue(turret.problem(), turret.problem().contains("counts the wrong way"));
        assertTrue("it turned to " + (real.position - 500), real.position < 540);
    }

    /** A driver's stick has no goal, so the watch looks at a hard push only. */
    @Test
    public void aTurretTurnedByAStickIsWatchedToo() {
        for (int fault = 0; fault < 3; fault++) {
            forgetZeros();
            real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.05, 0);
            real.position = 500;
            real.encoderDead = fault == 1;
            real.encoderBackward = fault == 2;
            Turret turret = new Turret(real);
            turret.manual(0.5);
            run(turret, OFF_AFTER_S);
            if (fault == 0) assertNull(turret.problem());
            else assertNotNull("fault " + fault, turret.problem());
        }
        forgetZeros();
        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.05, 0);
        real.friction = 2;
        Turret turret = new Turret(real);
        turret.manual(0.1); // too little to move it
        run(turret, 10);
        assertNull(turret.problem());
    }

    // ------------------------------------------------------------------------------------------------ counts from 0

    /** The hub lost power or the robot was restarted while the lift was up: the old zero is 22 in wrong. */
    @Test
    public void aLiftWhoseCountsStartedAgainHomesBeforeItMoves() {
        for (int when = 0; when < 3; when++) {
            Lift lift = lift(0.3, 0.6);
            lift.goTo(Lift.Setpoint.SCORE);
            run(lift, 5);
            assertEquals(22, real.position, 1);
            if (when == 0) {
                real.encoder = 0;
                lift = new Lift(real);
                assertFalse("the old zero is not used", lift.isHomed());
            } else if (when == 1) {
                lift = new Lift(real);
                real.encoder = 0; // after INIT, before START
            } else {
                real.encoder = 0; // in the middle of the OpMode
            }
            lift.goTo(Lift.Setpoint.SCORE);
            double highest = 0;
            for (int i = 0; i < 1500; i++) {
                run(lift, DT);
                highest = Math.max(highest, real.position);
            }
            assertNull(lift.problem());
            assertTrue("case " + when + ": it went up to " + highest, highest < 23.5);
            assertEquals("case " + when + ": it found zero and went on", 22, real.position, 1);
            forgetZeros();
        }
    }

    @Test
    public void oneFailedReadDoesNotSendTheLiftDown() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 5);
        double count = real.encoder;
        real.encoder = 0; // the SDK gives 0 when a read fails
        run(lift, 2 * DT);
        real.encoder = count;
        run(lift, 1);
        assertTrue(lift.isHomed());
        assertEquals(22, real.position, 1.5);
    }

    @Test
    public void aRestingLiftKeepsItsZeroAndASwitchCorrectsAWrongOne() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 5);
        lift = new Lift(real);
        assertTrue("it did not move between the OpModes", lift.isHomed());
        real.encoder += 1.5 * real.ticksPerUnit; // a belt slipped a little
        lift.goTo(0);
        run(lift, 6);
        assertEquals("resting on the switch", 0, real.position, 0.01);
        assertEquals("the switch corrected it", 0, lift.position(), 0.05);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 6);
        assertEquals(22, real.position, 1);
    }

    /** A switch that always reads pressed ends homing at any height; the lift must not climb from there. */
    @Test
    public void aSwitchThatStaysPressedSwitchesTheLiftOff() {
        real = new Mechanism(RobotConstants.Mechanisms.Lift.TICKS_PER_IN, 0.3, 0.6);
        real.position = 10;
        real.switchStuck = true;
        Lift lift = new Lift(real);
        lift.goTo(Lift.Setpoint.SCORE);
        double highest = 0;
        for (int i = 0; i < 300; i++) {
            run(lift, DT);
            highest = Math.max(highest, real.position);
        }
        assertTrue("it went to " + highest, highest < 14);
        assertEquals(0, real.volts, 0);
        assertTrue(lift.problem(), lift.problem().contains("limit switch stays pressed"));
    }

    @Test
    public void anImpossibleHeightIsNotDrivenFrom() {
        Lift lift = lift(0.3, 0.6);
        for (int i = 0; i < 40; i++) { // the count creeps away in small steps, so no single step looks wrong
            real.encoder -= real.ticksPerUnit / 2;
            real.switchBroken = true;
            run(lift, DT);
        }
        assertFalse(lift.isHomed());
    }

    @Test
    public void afterAnAutoErrorALiftWithoutZeroStaysOff() {
        real = new Mechanism(RobotConstants.Mechanisms.Lift.TICKS_PER_IN, 0.3, 0.6);
        real.position = 10;
        Lift lift = new Lift(real);
        run(lift, 0.1);
        assertTrue("homing", real.volts < 0);
        lift.holdStill();
        run(lift, 1);
        assertEquals(0, real.volts, 0);
        lift.rehome();
        run(lift, 0.1);
        assertTrue(real.volts < 0);
    }

    @Test
    public void aTurretWhoseCountsDoNotFitStaysOffUntilItsZeroIsSetAgain() {
        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.01, 0);
        real.position = 500;
        Turret turret = new Turret(real);
        turret.aim(60);
        run(turret, 3);
        assertEquals(560, real.position, 2);

        real.encoder = 0; // the robot was restarted
        turret = new Turret(real);
        turret.aim(80);
        run(turret, 1);
        assertEquals("it does not turn from a wrong angle", 560, real.position, 2);
        assertTrue(turret.problem(), turret.problem().contains("face forward"));

        real.position = 500; // somebody turned it forward and pressed INIT again
        turret = new Turret(real);
        assertNull(turret.problem());
        assertEquals(0, turret.readAngle(), 0.5);

        real.encoder += 5 * real.ticksPerUnit;
        assertEquals("INIT shows a small error", 5, turret.readAngle(), 0.5);
        turret.zeroHere();
        assertEquals(0, turret.readAngle(), 0.5);
        real.encoder = 40 * real.ticksPerUnit;
        for (int i = 0; i < 5; i++) {
            clock.advance(1); // a hand turns it during INIT: the count is right
            turret.readAngle();
        }
        assertNull(turret.problem());
    }

    @Test
    public void anArmWhoseCountsStartedAgainHomes() {
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        RobotConstants.Mechanisms.Arm.KG = 0; // the arm here weighs nothing
        Arm arm = new Arm(real);
        run(arm, 1);
        arm.goTo(90);
        run(arm, 4);
        assertEquals(90, real.position, 4);
        assertTrue(new Arm(real).isHomed());
        real.encoder = 0;
        arm = new Arm(real);
        assertFalse(arm.isHomed());
        arm.goTo(90);
        run(arm, 12);
        assertEquals(90, real.position, 4);
    }

    // ------------------------------------------------------------------------- an encoder that dies late or in a small move

    // With loops of 0.1 s the watch sees too little to always stop it before its end stop, but the push must end soon.
    private static final double[] LOOPS = {0.02, 0.05, 0.1};
    private static final double SLOW_LOOP_S = 0.1;
    private static final double PUSH_ENDS_S = 5.5;
    /** So few volts turn no motor. */
    private static final double STILL_VOLTS = 0.1;

    /** Near the goal the push is small, so the mechanism is not switched off. It must still not travel to its top stop. */
    @Test
    public void aLiftWhoseEncoderDiesNearTheGoalDoesNotReachItsTopStop() {
        for (double loop : LOOPS) {
            for (double at = 1; at <= 21.6; at += 0.7) {
                forgetZeros();
                Lift lift = lift(0.3, 0.6);
                real.dt = loop;
                lift.goTo(Lift.Setpoint.SCORE);
                for (int i = 0; i < 1000 && real.position < at; i++) run(lift, loop);
                assertTrue("it got to " + real.position, real.position >= at);
                real.encoderDead = true;
                run(lift, PUSH_ENDS_S);
                String name = loop + " s loops, died at " + at + ": it went to " + real.position;
                if (loop < SLOW_LOOP_S) assertTrue(name, real.position < 27);
                assertTrue(name + " with " + real.volts + " V", real.volts <= 0.6 + STILL_VOLTS);
                assertTrue(name, Math.abs(lift.position() - 22) <= 0.5 || lift.problem() != null || lift.notice() != null);
            }
        }
    }

    @Test
    public void aSmallMoveAfterTheEncoderDiedDoesNotCreepUp() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.INTAKE);
        run(lift, 3);
        lift.goTo(Lift.Setpoint.STOW);
        run(lift, 3);
        assertNull(lift.problem());
        real.encoderDead = true;
        lift.goTo(Lift.Setpoint.INTAKE);
        run(lift, 60);
        assertTrue("it went to " + real.position, real.position < 8);
        assertTrue(real.volts <= 0.6 + 1e-6);
    }

    /** This arm weighs nothing; {@link RandomMechanismsTest} has the arm with weight, which can fall over the top. */
    @Test
    public void anArmWhoseEncoderDiesLateDoesNotReachItsStop() {
        RobotConstants.Mechanisms.Arm.KG = 0; // the arm here weighs nothing
        for (double loop : LOOPS) {
            for (double at = 5; at <= 116; at += 3) {
                forgetZeros();
                real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
                Arm arm = new Arm(real);
                run(arm, 1);
                assertTrue(arm.isHomed());
                real.dt = loop;
                arm.goTo(120);
                for (int i = 0; i < 1000 && real.position < at; i++) run(arm, loop);
                real.encoderDead = true;
                run(arm, PUSH_ENDS_S);
                String name = loop + " s loops, died at " + at + ": it went to " + real.position;
                if (loop < SLOW_LOOP_S) assertTrue(name, real.position < 180);
                assertEquals(name, 0, real.volts, STILL_VOLTS);
                assertTrue(name, Math.abs(arm.position() - 120) <= 2.6 || arm.problem() != null || arm.notice() != null);
            }
        }
    }

    /** The second OpMode uses the zero of the first, and somebody plugged the encoder in the wrong way in between. */
    @Test
    public void aBackwardEncoderIsNamedInTheNextOpModeToo() {
        lift(0.3, 0.6);
        Lift lift = new Lift(real);
        assertTrue("the zero carries over", lift.isHomed());
        real.encoderBackward = true;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 1);
        assertNotNull(lift.problem());
        assertTrue(lift.problem(), lift.problem().contains("counts the wrong way"));

        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        RobotConstants.Mechanisms.Arm.KG = 0; // the arm here weighs nothing
        run(new Arm(real), 1);
        Arm arm = new Arm(real);
        assertTrue(arm.isHomed());
        real.encoderBackward = true;
        arm.goTo(90);
        run(arm, 0.6);
        assertNotNull(arm.problem());
        assertTrue(arm.problem(), arm.problem().contains("counts the wrong way"));
    }

    @Test
    public void aTurretWhoseEncoderDiesLateDoesNotReachItsStop() {
        for (double loop : LOOPS) {
            for (double at = 3; at <= 56; at += 3) {
                forgetZeros();
                real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.02, 0);
                real.position = 500;
                real.dt = loop;
                Turret turret = new Turret(real);
                turret.aim(60);
                for (int i = 0; i < 1000 && real.position < 500 + at; i++) run(turret, loop);
                real.encoderDead = true;
                run(turret, PUSH_ENDS_S);
                String name = loop + " s loops, died at " + at + ": it turned to " + (real.position - 500);
                if (loop < SLOW_LOOP_S) assertTrue(name, real.position < 600);
                assertEquals(name, 0, real.volts, STILL_VOLTS);
                assertTrue(name, Math.abs(turret.position() - 60) <= 1.5 || turret.problem() != null || turret.notice() != null);
            }
        }
    }

    // ------------------------------------------------------------------------------------- a direction that was never seen

    /** The zero is carried into the next OpMode, but nobody saw the encoder count the right way yet. */
    @Test
    public void aBackwardEncoderIsNamedInTheSecondOpModeToo() {
        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.02, 0);
        real.position = 500;
        run(new Turret(real), 0.1);
        real.encoderBackward = true;
        Turret turret = new Turret(real);
        turret.aim(45);
        run(turret, 2);
        assertTrue(turret.problem(), turret.problem().contains("counts the wrong way"));
        assertTrue("it turned to " + (real.position - 500), real.position < 540);

        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        RobotConstants.Mechanisms.Arm.KG = 0;
        run(new Arm(real), 1);
        Arm arm = new Arm(real);
        assertTrue(arm.isHomed());
        real.encoderBackward = true;
        arm.goTo(90);
        run(arm, 2);
        assertTrue(arm.problem(), arm.problem().contains("counts the wrong way"));

        lift(0.3, 0.6);
        Lift lift = new Lift(real);
        assertTrue(lift.isHomed());
        real.encoderBackward = true;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 2);
        assertTrue(lift.problem(), lift.problem().contains("counts the wrong way"));
    }

    /** Once it counted the right way, a load that pulls it back in the next OpMode is not a backward encoder. */
    @Test
    public void aProvenDirectionIsKeptForTheNextOpMode() {
        Lift auto = lift(0.3, 0.6);
        auto.goTo(Lift.Setpoint.SCORE);
        run(auto, 5);
        Lift teleOp = new Lift(real);
        assertTrue(teleOp.isHomed());
        real.gravity = 4; // a heavy piece pulls it down while the motor pushes up
        teleOp.goTo(Lift.Setpoint.SCORE);
        for (int i = 0; i < 100; i++) {
            run(teleOp, DT);
            assertTrue(teleOp.problem(), teleOp.problem() == null || !teleOp.problem().contains("wrong way"));
        }
    }

    // ------------------------------------------------------------------------------------- the arm and the turret, as the lift

    /** The hub counts from 0 again in the middle of the OpMode. */
    @Test
    public void anArmAndATurretThatLoseTheirCountWhileRunningDoNotDriveOn() {
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        RobotConstants.Mechanisms.Arm.KG = 0;
        Arm arm = new Arm(real);
        run(arm, 1);
        arm.goTo(90);
        run(arm, 4);
        real.encoder = 0;
        double highest = 0;
        for (int i = 0; i < 700; i++) {
            run(arm, DT);
            highest = Math.max(highest, real.position);
        }
        assertTrue("it swung to " + highest, highest < 100);
        assertEquals("it homed and went on", 90, real.position, 4);

        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.02, 0);
        real.position = 500;
        Turret turret = new Turret(real);
        turret.aim(60);
        run(turret, 3);
        assertEquals(560, real.position, 2);
        real.encoder = 0;
        run(turret, 2);
        assertEquals("it does not turn on", 560, real.position, 3);
        assertEquals(0, real.volts, 0);
        assertTrue(turret.problem(), turret.problem().contains("face forward"));

        for (int i = 0; i < 50; i++) { // somebody turns it to face forward
            real.position -= 1.2;
            real.encoder -= 1.2 * real.ticksPerUnit;
            run(turret, DT);
            assertFalse("not while it turns", turret.zeroAtRest());
        }
        run(turret, 0.3);
        assertFalse("nor right after that", turret.zeroAtRest());
        run(turret, 0.3);
        assertTrue(turret.zeroAtRest());
        assertNull(turret.problem());
        double forward = real.position;
        run(turret, 2);
        assertEquals("it waits for the next goal", forward, real.position, 0.01);
        turret.aim(20); // less than 30 degrees, so only the standstill can refuse
        run(turret, 0.1);
        assertFalse("not on its way to a goal", turret.zeroAtRest());
        run(turret, 3);
        assertEquals(forward + 20, real.position, 2);
        turret.manual(0.05);
        real.jammed = true;
        run(turret, 1);
        assertFalse("not while a stick turns it", turret.zeroAtRest());
        turret.stop();
        run(turret, 1);
        real.encoder = Double.NaN;
        run(turret, 1);
        assertFalse("not while its hub is silent", turret.zeroAtRest());
        assertNull("nothing changed", turret.problem());
    }

    private Turret turretAt(double deg) {
        forgetZeros();
        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.01, 0);
        real.friction = 0.05;
        real.position = 500;
        Turret turret = new Turret(real);
        turret.aim(deg);
        run(turret, 3);
        assertEquals(500 + deg, real.position, 2);
        return turret;
    }

    /** It was on its way to a goal when it stopped, so the old goal is still there. It must not keep the button from working. */
    @Test
    public void aTurretThatStoppedOnItsWayCanBeZeroed() {
        Turret turret = turretAt(-60);
        assertFalse("it works, and it does not face forward", turret.zeroAtRest());
        turret.aim(60);
        run(turret, 0.2);
        real.encoder += 5000;
        run(turret, 1);
        assertNotNull(turret.problem());
        assertTrue("its zero was lost", turret.zeroAtRest());

        for (int from = -20; from >= -60; from -= 40) {
            turret = turretAt(from);
            real.jammed = true;
            turret.aim(60);
            for (int i = 0; i < 100 && turret.notice() == null; i++) run(turret, DT);
            run(turret, 0.4);
            assertNull(turret.problem());
            assertNotNull(turret.notice());
            assertEquals("something only blocked it, so its angle is right", from == -20, turret.zeroAtRest());
        }
    }

    /** Its encoder died at 60 degrees, and the next goal is close by. The note must name a way that works. */
    @Test
    public void thePausedTurretsNoteLeadsToAGoodZero() {
        Turret turret = turretAt(60);
        real.encoderDead = true;
        turret.aim(80);
        run(turret, 8);
        assertNull(turret.problem());
        String note = turret.notice();
        assertTrue(note, note.contains("press STOP, turn the turret to face forward, press INIT, and hold DPAD_DOWN for 1"));
        assertFalse(note, note.contains("DPAD_UP"));
        turret.stop();
        real.position = 500; // forward
        real.encoderDead = false;
        turret = new Turret(real);
        turret.zeroHere(); // DPAD_DOWN during INIT
        run(turret, 0.1);
        assertEquals(0, turret.position(), 0.5);
        assertNull(turret.notice());
    }

    /** Something held the turret. In a match nobody can turn it by hand, but a button for the other direction frees it. */
    @Test
    public void aTurretThatWasHeldComesBackTheOtherWay() {
        Turret turret = turretAt(60);
        real.jammed = true;
        turret.aim(80);
        run(turret, 8);
        String note = turret.notice();
        assertTrue(note, note.contains("In a match, a button for the other direction may still turn it"));
        assertTrue(note, note.contains("A zero set at the wrong angle is worse"));
        real.jammed = false;
        turret.aim(0);
        run(turret, 3);
        assertEquals(0, turret.position(), 2);
        assertNull(turret.notice());
    }

    /** Five presses at 25 degrees would move both limits by 125 degrees. INIT with the turret forward starts over. */
    @Test
    public void smallCorrectionsOfTheZeroDoNotAddUp() {
        assertFalse(turretAt(35).zeroAtRest());
        Turret turret = turretAt(25);
        assertTrue(turret.zeroAtRest());
        assertFalse("it stands at 0 now, but 25 from the zero of INIT", correctedAt(turret, 25));
        assertFalse("nor in the next OpMode", correctedAt(new Turret(real), 25));
        turret.zeroHere();
        assertTrue("INIT set a new zero", correctedAt(turret, 25));
        assertTrue("back toward the zero of INIT", correctedAt(turret, -25));
    }

    /** Turns to {@code deg} and presses the zero button. */
    private boolean correctedAt(Turret turret, double deg) {
        turret.aim(deg);
        run(turret, 3);
        return turret.zeroAtRest();
    }

    /** A push of less than 3 volts may not move a healthy turret. A harder one does, so then its encoder must count. */
    @Test
    public void onlyAStickOfThreeVoltsIsWatched() {
        for (double volts : new double[]{2.5, 3.5}) {
            forgetZeros();
            real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.05, 0);
            real.encoderDead = true;
            Turret turret = new Turret(real);
            turret.manual(volts / 12);
            run(turret, 10);
            assertEquals(volts + " V: " + turret.problem(), volts > 3, turret.problem() != null);
        }
    }

    /** Hard volts for only one loop, then the hub starts again and the turret coasts. Its speed was not seen yet. */
    @Test
    public void theVoltsBeforeARestartCountForATurretToo() {
        Turret turret = turretAt(-60);
        turret.manual(0.6);
        run(turret, DT);
        assertTrue("power " + turret.power() + ", " + turret.notice(), turret.power() > 0.5);
        real.encoder = Double.NaN;
        run(turret, DT);
        clock.advance(0.25);
        real.encoder = 30 * real.ticksPerUnit; // from 0 again, and 30 degrees farther
        turret.update();
        assertNotNull(turret.problem());
    }

    /** The turret does not rehome, so no text may say so. The advice comes before "If it happens again". */
    @Test
    public void theTurretsTextsNameItsOwnButton() {
        for (int bound = 0; bound < 2; bound++) {
            RobotConstants.Controls.OPERATOR_TURRET_ZERO = bound == 1 ? RobotConstants.Button.X : RobotConstants.Button.NONE;
            forgetZeros();
            Turret turret = turretAt(0);
            real.encoderDead = true;
            turret.aim(60);
            StringBuilder texts = new StringBuilder();
            for (int i = 0; i < 500 && turret.problem() == null; i++) {
                run(turret, DT);
                texts.append(turret.notice());
            }
            String problem = turret.problem();
            assertNotNull(problem);
            texts.append(problem);
            assertFalse(problem, texts.toString().contains("rehome"));
            assertEquals(problem, bound == 1, texts.toString().contains("hold X for 1 second"));
            assertFalse(problem, texts.toString().contains("NONE"));
            assertTrue(problem, problem.indexOf("face forward") < problem.indexOf("If it happens again"));
        }
    }

    @Test
    public void anImpossibleHeightAboveTheTopIsNotDrivenFrom() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 5);
        for (int i = 0; i < 40 && lift.isHomed(); i++) { // small steps, so no single step looks wrong
            real.encoder += real.ticksPerUnit / 2;
            run(lift, DT);
        }
        assertFalse(lift.isHomed());
        assertTrue("only a little above the top: " + lift.position(), lift.position() < 30);
    }

    @Test
    public void anImpossibleAngleBelowIsNotDrivenFrom() {
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        RobotConstants.Mechanisms.Arm.KG = 0;
        Arm arm = new Arm(real);
        run(arm, 1);
        assertTrue(arm.isHomed());
        for (int i = 0; i < 40 && arm.isHomed(); i++) {
            real.encoder -= 2 * real.ticksPerUnit;
            run(arm, DT);
        }
        assertFalse(arm.isHomed());
    }

    @Test
    public void theArmsSwitchCorrectsItsZeroAndStopsItsPush() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Arm.KG = 0;
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        Arm arm = new Arm(real);
        run(arm, 1);
        arm.goTo(90);
        run(arm, 4);
        real.encoder += 6 * real.ticksPerUnit; // a chain skipped a tooth
        arm.goTo(0);
        run(arm, 6);
        assertEquals("resting on the switch", 0, real.position, 0.01);
        assertEquals("the switch corrected it", 0, arm.position(), 0.5);

        arm.goTo(90);
        run(arm, 4);
        assertEquals(90, real.position, 4);
        real.encoder += 6 * real.ticksPerUnit;
        arm.goTo(0);
        for (int i = 0; i < 300; i++) {
            run(arm, DT);
            if (real.limitPressed() && i > 0) {
                run(arm, DT);
                assertTrue("it does not push down into its pressed switch: " + real.volts, real.volts >= 0);
            }
        }
    }

    @Test
    public void aSwitchThatStaysPressedSwitchesTheArmOff() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Arm.KG = 0;
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        real.position = 40;
        real.switchStuck = true;
        Arm arm = new Arm(real);
        arm.goTo(90);
        run(arm, 4);
        assertTrue("it went to " + real.position, real.position < 80);
        assertEquals(0, real.volts, 0);
        assertTrue(arm.problem(), arm.problem().contains("limit switch stays pressed"));
    }

    @Test
    public void afterAnAutoErrorAnArmWithoutZeroStaysOff() {
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        real.position = 60;
        Arm arm = new Arm(real);
        run(arm, 0.1);
        assertTrue("homing", real.volts < 0);
        arm.holdStill();
        run(arm, 1);
        assertEquals(0, real.volts, 0);
    }

    /** One count of 0 is not the bottom: a switch that is pressed for real must not correct zero with it. */
    @Test
    public void oneWrongCountOnTheSwitchDoesNotMoveZero() {
        real = new Mechanism(RobotConstants.Mechanisms.Lift.TICKS_PER_IN, 0.3, 0.6);
        real.encoder = 12 * real.ticksPerUnit; // the hub counts since the robot was switched on
        Lift lift = new Lift(real);
        run(lift, 1);
        assertTrue(lift.isHomed());
        lift = new Lift(real); // the next OpMode, resting on the switch
        double count = real.encoder;
        real.encoder = 0;
        run(lift, DT);
        real.encoder = count;
        run(lift, 1);
        assertTrue(lift.isHomed());
        assertEquals(0, lift.position(), 0.05);
        assertNull(lift.problem());
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 5);
        assertEquals(22, real.position, 1);

        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        real.encoder = 60 * real.ticksPerUnit;
        Arm arm = new Arm(real);
        run(arm, 1);
        assertTrue(arm.isHomed());
        arm = new Arm(real);
        count = real.encoder;
        real.encoder = 0;
        run(arm, DT);
        real.encoder = count;
        run(arm, 1);
        assertTrue(arm.isHomed());
        assertEquals(0, arm.position(), 0.5);
        assertNull(arm.problem());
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

    /** All kinds of healthy lifts, with fast and slow loops and small and large moves. */
    @Test
    public void healthyLiftsOfManyKindsKeepTheirPower() {
        for (double loop : new double[]{0.01, 0.02, 0.05, 0.1}) {
            for (double kv : new double[]{0.25, 0.4, 1.0}) {
                for (double gravity = 0; gravity <= 2.8; gravity += 0.4) {
                    if (loop == 0.1 && kv == 1 && gravity > 2.2) continue; // three short tries do not lift this one
                    forgetZeros();
                    Lift lift = lift(kv, gravity);
                    real.dt = loop;
                    String name = loop + " s loops, kV " + kv + ", gravity " + gravity;
                    for (double goal : new double[]{22, 1, 0.5, 2, 21, 22, 10, 11, 0}) {
                        lift.goTo(goal);
                        run(lift, 10); // a lift that is much heavier than KG says starts late
                        assertNull(name + " to " + goal + " at " + real.position, lift.problem());
                        // the motor holds a lift that is lighter than KG says a little too high near its bottom stop
                        if (kv == 1 && gravity < 0.5 && goal <= 2) continue;
                        double hangs = Math.max(0, goal - (gravity - 0.6) / 0.8);
                        assertEquals(name + " to " + goal, hangs, real.position, 1);
                    }
                }
            }
        }
    }

    /** A cable that snags for a moment: nobody has to press anything. */
    @Test
    public void aLiftThatWasHeldForAMomentGoesOnByItself() {
        for (double at = 19; at <= 21; at += 0.5) {
            for (double held : new double[]{0.4, 1, 2}) {
                forgetZeros();
                Lift lift = lift(0.3, 0.6);
                lift.goTo(Lift.Setpoint.SCORE);
                for (int i = 0; i < 1000 && real.position < at; i++) run(lift, DT);
                real.jammed = true;
                run(lift, held);
                real.jammed = false;
                run(lift, 5);
                String name = "held at " + at + " for " + held + " s";
                assertNull(name, lift.problem());
                assertNull(name, lift.notice());
                assertEquals(name, 22, real.position, 0.5);
            }
        }
    }

    /** Something held it for a moment: the same button starts it again, before the clock does. */
    @Test
    public void theSameButtonTriesAgainAtOnce() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(20);
        run(lift, 5);
        real.jammed = true;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 2.4);
        assertNotNull(lift.notice());
        real.jammed = false;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 0.7);
        assertEquals(22, real.position, 0.5);
        assertNull(lift.notice());
    }

    /** Three tries in a row failed, so it may be a dead encoder: the button alone does not push any more. */
    @Test
    public void afterThreeFailedTriesTheSameButtonDoesNotPush() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(20);
        run(lift, 5);
        real.jammed = true;
        for (int press = 0; press < 3; press++) { // each press is a failed try too, and the clock may add one
            lift.goTo(Lift.Setpoint.SCORE);
            run(lift, 2);
        }
        assertNull("friction could hold it against this small push", lift.problem());
        assertTrue(lift.notice(), lift.notice().contains("encoder cable first, then rehome or press INIT again"));
        real.jammed = false;
        for (int press = 0; press < 10; press++) {
            lift.goTo(press % 2 == 0 ? 22 : 21.5); // another goal that is not farther away does not help either
            for (int i = 0; i < 100; i++) {
                run(lift, DT);
                assertEquals("press " + press + " only holds the weight", 0.6, real.volts, 0.01);
            }
        }
        lift.rehome();
        run(lift, 20);
        assertTrue(lift.isHomed());
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 5);
        assertEquals("a rehome starts the count again", 22, real.position, 0.5);
        assertNull(lift.notice());
    }

    /** Friction can hold a lift against the small push of a short move, so that does not use up the tries of a long one. */
    @Test
    public void aGoalFartherAwayGetsItsOwnTries() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(20);
        run(lift, 5);
        real.jammed = true;
        lift.goTo(21);
        run(lift, 10);
        lift.goTo(5);
        run(lift, 1);
        real.jammed = false;
        run(lift, 1.5);
        assertTrue("it goes on by itself, at " + real.position, real.position < 18);
        run(lift, 4);
        assertNull(lift.problem());
        assertEquals(5, real.position, 0.5);
    }

    /** When something moves the encoder, it works, so the tries start again. */
    @Test
    public void countsOfTheEncoderStartTheTriesAgain() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(20);
        run(lift, 5);
        real.jammed = true;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 20);
        real.encoder += 50; // one jump is no motion: it may be a loose cable
        run(lift, 5);
        assertEquals("one jump starts no new try", 0.6, real.volts, 0.01);
        for (int i = 0; i < 5; i++) { // a hand pulls it down a little
            real.encoder -= 3;
            run(lift, DT);
        }
        real.jammed = false;
        run(lift, 4);
        assertEquals(22, real.position, 0.5);
        assertNull(lift.notice());
    }

    @Test
    public void smallStepsOfTheGoalAreFollowed() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(10);
        run(lift, 5);
        for (int step = 1; step <= 10; step++) {
            lift.goTo(10 + 0.1 * step);
            run(lift, 0.5);
        }
        run(lift, 2);
        assertTrue("at " + real.position, lift.atTarget());
        assertEquals(11, real.position, 0.3);

        real = new Mechanism(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0.02, 0);
        real.position = 500;
        Turret turret = new Turret(real);
        for (double t = 0; t < 40; t += DT) { // it follows a target that turns 1 degree per second
            turret.aim(t);
            run(turret, DT);
            assertEquals("after " + t + " s", 500 + t, real.position, 1.5);
        }
    }

    /** It sinks a little when only KG is held. That proves its encoder, but only until the encoder dies. */
    @Test
    public void aLiftHeavierThanKgIsWatchedToo() {
        for (double gravity : new double[]{0.7, 0.8, 0.9, 1.1}) {
            forgetZeros();
            Lift lift = lift(0.3, gravity);
            lift.goTo(10);
            run(lift, 10);
            assertNull(lift.problem());
            assertEquals("it does not sink", 10, real.position, 0.8);
            lift.goTo(Lift.Setpoint.STOW);
            run(lift, 4);
            real.encoderDead = true;
            lift.goTo(Lift.Setpoint.INTAKE);
            run(lift, 120);
            assertTrue("weight " + gravity + ": it went to " + real.position, real.position < 6);
            assertTrue(lift.problem() != null || lift.notice() != null);
        }
    }

    /** Another robot pushes the arm back at the start of its first move. */
    @Test
    public void aPushedArmIsNotCalledBackward() {
        RobotConstants.Mechanisms.Arm.KG = 0;
        real = new Mechanism(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, 0.02, 0);
        Arm arm = new Arm(real);
        run(arm, 1);
        real.position += 60; // somebody raised it in small steps, so nobody saw the motor turn it
        real.encoder += 60 * real.ticksPerUnit;
        arm.zeroHere();
        arm.goTo(20);
        real.gravity = 1.9; // the push
        run(arm, 1);
        assertNull(arm.problem(), arm.problem());
        real.gravity = 0;
        run(arm, 6);
        assertNull(arm.problem(), arm.problem());
        assertEquals(20, arm.position(), 2.5);
    }

    /** Something holds it for a while: it gets its push back with the next goal, and nothing is switched off. */
    @Test
    public void aLiftHeldNearItsGoalGoesOnWithTheNextOne() {
        Lift lift = lift(0.3, 0.6);
        lift.goTo(20);
        run(lift, 5);
        real.jammed = true;
        lift.goTo(21);
        run(lift, 10);
        assertNull(lift.problem());
        assertTrue(lift.notice(), lift.notice().contains("stopped before its goal"));
        assertEquals("only the weight", 0.6, real.volts, 1e-6);
        real.jammed = false;
        lift.goTo(Lift.Setpoint.SCORE);
        run(lift, 5);
        assertNull(lift.problem());
        assertNull(lift.notice());
        assertEquals(22, real.position, 1);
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
