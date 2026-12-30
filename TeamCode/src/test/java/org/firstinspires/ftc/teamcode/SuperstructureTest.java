// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.KineticRoles;
import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticNamedCommands;
import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;
import com.kinetic.core.Topic;

import org.firstinspires.ftc.teamcode.Superstructure.State;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Superstructure over an intake, a claw, and a flywheel on fake IOs: every transition, the goals each state sends, the
 * automatic steps (INTAKE to STOW on a held piece, SCORE releasing once ready), the named commands and when they
 * finish, commands with their mechanisms disabled as logged no-ops (one line each), and heldCount published only when
 * held pieces are known.
 */
public class SuperstructureTest {
    private static final double DT = 0.02;
    private static final double EPS = 1e-9;

    /** Rollers and a piece sensor the test sets by hand. */
    static final class FakeIntakeIO implements Intake.IntakeIO {
        double power;
        double distanceCm = Double.NaN;
        boolean failing;

        @Override
        public void setPower(double p) {
            if (failing) throw new IllegalStateException("roller device failed");
            power = p;
        }

        @Override
        public double pieceDistanceCm() {
            return distanceCm;
        }

        @Override
        public double batteryVolts() {
            return 12.0;
        }
    }

    /** A claw servo that remembers its last position. */
    static final class FakeClawIO implements Claw.ClawIO {
        double position = Double.NaN;

        @Override
        public void setPosition(double p) {
            position = p;
        }
    }

    /** A flywheel that spins at exactly the speed the test sets. */
    static final class FakeFlywheelIO implements Flywheel.FlywheelIO {
        double positionTicks;
        double velocityTicksPerSec;
        double power;

        @Override
        public double positionTicks() {
            return positionTicks;
        }

        @Override
        public double velocityTicksPerSec() {
            return velocityTicksPerSec;
        }

        @Override
        public double batteryVolts() {
            return 12.0;
        }

        @Override
        public void setPower(double p) {
            power = p;
        }
    }

    /** A clock the test moves by hand (Kinetic's auto clock, which the mechanisms read). */
    static final class Clock implements KineticClock {
        double now = 100;

        @Override
        public double nowS() {
            return now;
        }
    }

    private final List<String> logLines = new ArrayList<String>();
    private Clock clock;
    private FakeIntakeIO intakeIO;
    private FakeClawIO clawIO;
    private FakeFlywheelIO flywheelIO;
    private Intake intake;
    private Claw claw;
    private Flywheel flywheel;
    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        clock = new Clock();
        KineticCommands.setClock(clock);
        constants.install();
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        intakeIO = new FakeIntakeIO();
        clawIO = new FakeClawIO();
        flywheelIO = new FakeFlywheelIO();
        intake = new Intake(intakeIO);
        claw = new Claw(clawIO);
        flywheel = new Flywheel(flywheelIO);
        KineticCore.get().topics().remove(Superstructure.HELD_TOPIC);
        logLines.clear();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (Superstructure.NAME.equals(src)) logLines.add(level + ": " + msg);
            }
        });
    }

    @After
    public void tearDown() {
        KineticCore.get().setLogSink(null);
        KineticCommands.setClock(null);
        KineticNamedCommands.clear();
        constants.restore();
    }

    private Superstructure full() {
        return new Superstructure(null, null, flywheel, null, intake, claw);
    }

    /** One loop as Robot runs it: the mechanisms' updates, then the superstructure's. */
    private void step(Superstructure s, boolean flywheelAtTarget) {
        clock.now += DT;
        double rpm = flywheelAtTarget && !Double.isNaN(flywheel.targetRpm()) ? flywheel.targetRpm() : 0;
        flywheelIO.velocityTicksPerSec = rpm / 60 * RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV
                * RobotConstants.Mechanisms.Flywheel.GEAR_RATIO;
        flywheelIO.positionTicks += flywheelIO.velocityTicksPerSec * DT;
        intake.update();
        claw.update();
        flywheel.update();
        s.update();
    }

    /** The intake reads its sensor only sometimes: long enough for its next reading. */
    private void stepUntilTheNextRead(Superstructure s) {
        for (double t = 0; t < 0.1 + DT; t += DT) step(s, false);
    }

    private void holdPiece(boolean held) {
        intakeIO.distanceCm = held ? RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2 : Double.NaN;
    }

    private static Object topicValue(String name) {
        Topic t = KineticCore.get().topics().get(name);
        return t == null ? null : t.value();
    }

    // ------------------------------------------------------------------------------------------------ states

    @Test
    public void startsIdleAndIdleStopsEverything() {
        Superstructure s = full();
        assertSame(State.IDLE, s.state());
        s.score();
        step(s, false);
        s.idle();
        assertSame(State.IDLE, s.state());
        assertNull(intake.setpoint());
        assertNull(claw.setpoint());
        assertTrue("the flywheel stopped", Double.isNaN(flywheel.targetRpm()));
    }

    @Test
    public void everyTransitionReachesItsState() {
        State[] all = State.values();
        for (State from : all) {
            for (State to : all) {
                Superstructure s = full();
                assertTrue(s.go(from));
                assertSame(from, s.state());
                assertTrue(from + " to " + to, s.go(to));
                assertSame(from + " to " + to, to, s.state());
            }
        }
    }

    @Test
    public void intakeOpensTheClawAndRunsTheIntakeIn() {
        Superstructure s = full();
        assertTrue(s.intake());
        assertSame(State.INTAKE, s.state());
        assertSame(Intake.Setpoint.IN, intake.setpoint());
        assertSame(Claw.Setpoint.OPEN, claw.setpoint());
        assertTrue("the flywheel is stopped", Double.isNaN(flywheel.targetRpm()));
    }

    @Test
    public void intakeStowsItselfOnceAPieceIsHeld() {
        Superstructure s = full();
        s.intake();
        step(s, false);
        assertSame(State.INTAKE, s.state());
        holdPiece(true);
        stepUntilTheNextRead(s);
        assertSame("a held piece ends INTAKE", State.STOW, s.state());
        assertSame("the piece is held", Intake.Setpoint.HOLD, intake.setpoint());
        assertSame(Claw.Setpoint.CLOSED, claw.setpoint());
    }

    /** INTAKE pressed by mistake and STOW right after it, with a piece in the robot: the rollers keep holding it. */
    @Test
    public void aQuickStowAfterIntakeKeepsHoldingThePiece() {
        for (int loops = 0; loops <= 6; loops++) {
            Superstructure s = full();
            holdPiece(true);
            s.stow();
            stepUntilTheNextRead(s);
            s.stow();
            s.intake();
            for (int i = 0; i < loops; i++) step(s, false);
            s.stow();
            stepUntilTheNextRead(s);
            assertSame(loops + " loops later", Intake.Setpoint.HOLD, intake.setpoint());
        }
    }

    /** The sensor is read only sometimes, so a piece can come or go just before STOW. The next reading decides again. */
    @Test
    public void stowFollowsTheNextReading() {
        for (int held = 0; held < 2; held++) {
            Superstructure s = full();
            holdPiece(held == 0);
            s.go(held == 0 ? State.EJECT : State.INTAKE);
            step(s, false);
            holdPiece(held == 1);
            s.stow();
            for (int i = 0; i < (held == 1 ? 1 : 6); i++) stepUntilTheNextRead(s);
            assertSame(State.STOW, s.state());
            assertSame("held " + held, held == 1 ? Intake.Setpoint.HOLD : null, intake.setpoint());
        }
    }

    /** One reading can miss the piece. Rollers that stop then could drop it. */
    @Test
    public void stowKeepsHoldingWhenAReadingMissesThePiece() {
        Superstructure s = full();
        holdPiece(true);
        s.stow();
        stepUntilTheNextRead(s);
        for (int i = 0; i < 10; i++) {
            holdPiece(false);
            for (double t = 0; t < 0.4; t += DT) {
                step(s, false);
                assertSame(Intake.Setpoint.HOLD, intake.setpoint());
            }
            holdPiece(true);
            stepUntilTheNextRead(s);
        }
    }

    /** The same when the operator presses STOW again at that moment, or cancels SCORE with it. */
    @Test
    public void pressingStowKeepsHoldingWhenAReadingMissedThePiece() {
        for (State from : new State[]{State.STOW, State.SCORE}) {
            Superstructure s = full();
            holdPiece(true);
            s.stow();
            stepUntilTheNextRead(s);
            s.go(from);
            for (int i = 0; i < 10; i++) stepUntilTheNextRead(s); // SCORE can take longer than STOW waits for a piece
            holdPiece(false);
            stepUntilTheNextRead(s);
            assertFalse(intake.hasPiece());
            s.stow();
            assertSame("from " + from, Intake.Setpoint.HOLD, intake.setpoint());
            for (int i = 0; i < 6; i++) stepUntilTheNextRead(s);
            assertNull("the piece is really gone", intake.setpoint());
        }
    }

    /** After EJECT there is nothing left to hold: STOW stops the rollers at once. */
    @Test
    public void stowStopsRollersThatPushedThePieceOut() {
        Superstructure s = full();
        holdPiece(true);
        s.eject();
        stepUntilTheNextRead(s);
        holdPiece(false);
        stepUntilTheNextRead(s);
        s.stow();
        assertNull(intake.setpoint());
    }

    /** IDLE stops every mechanism, also with a piece at the sensor. */
    @Test
    public void idleDoesNotStartToHold() {
        Superstructure s = full();
        holdPiece(true);
        s.stow();
        stepUntilTheNextRead(s);
        s.idle();
        for (int i = 0; i < 3; i++) stepUntilTheNextRead(s);
        assertTrue(intake.hasPiece());
        assertNull(intake.setpoint());
    }

    /** STOW only changes rollers that hold or stand: your own run() and command() go on. */
    @Test
    public void stowDoesNotCancelTheIntakesOwnCommands() {
        Superstructure s = full();
        holdPiece(true);
        s.stow();
        stepUntilTheNextRead(s);
        KineticCommand out = intake.command(Intake.Setpoint.OUT);
        out.initialize();
        for (int i = 0; i < 50; i++) step(s, false);
        assertSame(State.STOW, s.state());
        assertSame(Intake.Setpoint.OUT, intake.setpoint());
        assertFalse(out.isFinished());
        holdPiece(false);
        stepUntilTheNextRead(s);
        assertTrue(out.isFinished());
        for (int i = 0; i < 10; i++) stepUntilTheNextRead(s);
        assertSame("OUT goes on without a piece", Intake.Setpoint.OUT, intake.setpoint());

        KineticCommand in = intake.command(Intake.Setpoint.IN);
        in.initialize();
        for (int i = 0; i < 50; i++) step(s, false);
        assertSame(Intake.Setpoint.IN, intake.setpoint());
        assertFalse(in.isFinished());
        holdPiece(true);
        stepUntilTheNextRead(s);
        assertTrue(in.isFinished());
        assertSame(Intake.Setpoint.HOLD, intake.setpoint());
    }

    /** The code around the mechanisms switches a failed one off. STOW must not send to it outside of that. */
    @Test
    public void stowSendsNothingToAnIntakeThatStands() {
        Superstructure s = full();
        s.stow();
        stepUntilTheNextRead(s);
        intakeIO.failing = true;
        s.update();
        assertNull(intake.setpoint());
    }

    @Test
    public void intakeWithoutASensorStaysUntilTold() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        Superstructure s = full();
        s.intake();
        holdPiece(true);
        for (int i = 0; i < 10; i++) step(s, false);
        assertSame(State.INTAKE, s.state());
        assertFalse(s.heldKnown());
        KineticCommand c = s.command(State.INTAKE);
        c.initialize();
        assertTrue("without a sensor the intake command finishes at once", c.isFinished());
    }

    @Test
    public void scoreSpinsUpThenReleasesOnceReady() {
        Superstructure s = full();
        holdPiece(true);
        step(s, false);
        assertTrue(s.score());
        assertSame(State.SCORE, s.state());
        assertSame(Flywheel.Setpoint.SHOT, flywheel.setpoint());
        assertSame("the piece stays held", Intake.Setpoint.HOLD, intake.setpoint());
        assertSame(Claw.Setpoint.CLOSED, claw.setpoint());
        for (int i = 0; i < 5; i++) step(s, false);
        assertFalse("not at speed", s.ready());
        assertFalse(s.released());
        assertSame(Claw.Setpoint.CLOSED, claw.setpoint());
        double rampS = RobotConstants.Mechanisms.Flywheel.SHOT_RPM / RobotConstants.Mechanisms.Flywheel.RAMP_RPM_PER_S;
        for (double t = 0; t < rampS + 0.2 && !s.released(); t += DT) step(s, true);
        assertTrue(s.ready());
        assertTrue("released once ready", s.released());
        assertSame(Claw.Setpoint.OPEN, claw.setpoint());
        assertSame(State.SCORE, s.state());
    }

    @Test
    public void stowFromEveryStateClosesTheClawAndStopsTheFlywheel() {
        for (State from : State.values()) {
            for (int held = 0; held < 2; held++) {
                Superstructure s = full();
                s.go(from);
                holdPiece(held == 1);
                stepUntilTheNextRead(s);
                assertTrue(s.stow());
                assertSame(from + " to STOW", State.STOW, s.state());
                assertSame(Claw.Setpoint.CLOSED, claw.setpoint());
                assertTrue(Double.isNaN(flywheel.targetRpm()));
                if (held == 1) assertSame("holds the piece", Intake.Setpoint.HOLD, intake.setpoint());
                else assertNull("no piece: rollers off", intake.setpoint());
            }
        }
    }

    @Test
    public void ejectPushesOutAndOpensTheClawLeavingTheFlywheel() {
        Superstructure s = full();
        s.score();
        assertTrue(s.eject());
        assertSame(State.EJECT, s.state());
        assertSame(Intake.Setpoint.OUT, intake.setpoint());
        assertSame(Claw.Setpoint.OPEN, claw.setpoint());
        assertSame("eject leaves the flywheel alone", Flywheel.Setpoint.SHOT, flywheel.setpoint());
    }

    // ------------------------------------------------------------------------------------------------ commands

    @Test
    public void namedCommandsAreRegistered() {
        KineticNamedCommands.clear();
        full().registerNamedCommands();
        for (String name : Superstructure.COMMANDS) assertTrue(name, KineticNamedCommands.has(name));
        assertEquals("intake", Superstructure.INTAKE);
        assertEquals("score", Superstructure.SCORE);
        assertEquals("stow", Superstructure.STOW);
        assertEquals("eject", Superstructure.EJECT);
    }

    @Test
    public void commandsFinishWhenTheirJobIsDone() {
        Superstructure s = full();
        KineticCommand in = s.command(State.INTAKE);
        in.initialize();
        assertSame(State.INTAKE, s.state());
        step(s, false);
        assertFalse("no piece yet", in.isFinished());
        holdPiece(true);
        stepUntilTheNextRead(s);
        assertTrue("a piece is held", in.isFinished());

        KineticCommand score = s.command(State.SCORE);
        score.initialize();
        step(s, false);
        assertFalse(score.isFinished());
        for (int i = 0; i < 200 && !score.isFinished(); i++) step(s, true);
        assertTrue("released and the claw finished opening", score.isFinished());
        assertTrue(claw.atTarget());

        KineticCommand eject = s.command(State.EJECT);
        eject.initialize();
        step(s, false);
        assertFalse("still holds the piece", eject.isFinished());
        holdPiece(false);
        stepUntilTheNextRead(s);
        assertTrue(eject.isFinished());
        assertSame("the rollers keep running until the next command", Intake.Setpoint.OUT, intake.setpoint());

        KineticCommand stow = s.command(State.STOW);
        stow.initialize();
        assertTrue("no lift, arm, or turret to wait for", stow.isFinished());
    }

    @Test
    public void aCommandLeftEarlyFinishes() {
        Superstructure s = full();
        KineticCommand score = s.command(State.SCORE);
        score.initialize();
        assertFalse(score.isFinished());
        s.stow();
        assertTrue(score.isFinished());
    }

    @Test
    public void commandsWithEveryMechanismDisabledAreLoggedNoOps() {
        Superstructure s = new Superstructure(null, null, null, null, null, null);
        assertTrue(s.empty());
        for (int round = 0; round < 2; round++) {
            assertFalse(s.intake());
            assertFalse(s.score());
            assertFalse(s.stow());
            assertFalse(s.eject());
            s.update();
            s.publish();
            assertSame(State.IDLE, s.state());
        }
        assertEquals("one line per command, however often it is called", 4, logLines.size());
        for (String line : logLines) {
            assertTrue(line, line.startsWith("warn: The "));
            assertTrue(line, line.contains("does nothing"));
            assertTrue(line, line.contains("RobotConstants.Mechanisms"));
        }

        // the named commands, as an auto runs them: a no-op that finishes at once, never a crash
        s.registerNamedCommands();
        for (State target : new State[]{State.INTAKE, State.SCORE, State.STOW, State.EJECT}) {
            KineticCommand c = s.command(target);
            c.initialize();
            c.execute();
            assertTrue(target + " finishes at once", c.isFinished());
            c.end(false);
        }
        assertEquals("still one line each", 4, logLines.size());
        s.idle();
        assertSame(State.IDLE, s.state());
    }

    @Test
    public void aCommandRunsWhenAnyOfItsMechanismsIsEnabled() {
        Superstructure flywheelOnly = new Superstructure(null, null, flywheel, null, null, null);
        assertTrue(flywheelOnly.score());
        assertTrue(flywheelOnly.stow());
        assertFalse("eject needs the intake or the claw", flywheelOnly.eject());
        assertFalse("intake needs the intake, claw, lift, or arm", flywheelOnly.intake());
        assertSame(State.STOW, flywheelOnly.state());
        assertEquals(2, logLines.size());

        Superstructure clawOnly = new Superstructure(null, null, null, null, null, claw);
        assertTrue(clawOnly.intake());
        assertTrue(clawOnly.eject());
        assertTrue(clawOnly.score());
        assertTrue(clawOnly.stow());
        assertEquals("no new lines", 2, logLines.size());
    }

    // ------------------------------------------------------------------------------------------------ heldCount

    @Test
    public void heldCountIsPublishedOnlyWhenKnown() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        Superstructure noSensor = full();
        holdPiece(true);
        step(noSensor, false);
        noSensor.publish();
        assertFalse(noSensor.heldKnown());
        assertEquals(0, noSensor.heldCount());
        assertNull("no guess without a sensor", KineticCore.get().topics().get(Superstructure.HELD_TOPIC));
        assertEquals("IDLE", topicValue(Superstructure.STATE_TOPIC));

        Superstructure noIntake = new Superstructure(null, null, flywheel, null, null, claw);
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        noIntake.publish();
        assertFalse(noIntake.heldKnown());
        assertNull("no intake: nothing known", KineticCore.get().topics().get(Superstructure.HELD_TOPIC));

        Superstructure withSensor = full();
        holdPiece(true);
        stepUntilTheNextRead(withSensor);
        withSensor.publish();
        assertTrue(withSensor.heldKnown());
        assertEquals(1, withSensor.heldCount());
        Topic t = KineticCore.get().topics().get(Superstructure.HELD_TOPIC);
        assertNotNull(t);
        assertEquals(1.0, (Double) t.value(), EPS);
        assertNotNull(t.meta());
        assertEquals(KineticRoles.HELD_COUNT, t.meta().get("role"));

        holdPiece(false);
        stepUntilTheNextRead(withSensor);
        withSensor.publish();
        assertEquals(0.0, (Double) topicValue(Superstructure.HELD_TOPIC), EPS);
    }
}
