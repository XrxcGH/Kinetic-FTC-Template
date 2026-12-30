// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;

import org.firstinspires.ftc.teamcode.Superstructure.State;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

/**
 * The order of docs/TUNING.md ({@link LiftArmOrder}) in the real Superstructure, with a simulated lift and arm that have
 * weight and friction: START, SCORE, STOW, rehome, and a lift or an arm that fails on the way.
 */
public class LiftArmOrderTest {
    private static final double DT = 0.02;
    private static final double ARM_IN_DEG = 20;
    private static final double LIFT_UP_IN = 20;

    /** A motor that lifts a weight against friction, between two stops. */
    private abstract static class Plant {
        final double kv;
        final double top;
        final double ticksPerUnit;
        double at;
        double speed;
        double volts;
        /** What the count is off, for example after the hub started again. */
        double offset;
        boolean silent;
        boolean dead;
        boolean switchBroken;
        boolean throwing;
        double deadTicks;
        double friction = 0.1;
        /** Seconds of pushing against the top stop. */
        double againstTheTop;

        Plant(double kv, double top, double ticksPerUnit) {
            this.kv = kv;
            this.top = top;
            this.ticksPerUnit = ticksPerUnit;
        }

        abstract double weight();

        void step() {
            double dt = DT / 8;
            for (int i = 0; i < 8; i++) {
                double push = volts - weight();
                boolean stuck = Math.abs(push) <= (speed == 0 ? 1.2 * friction : friction);
                double goal = stuck ? 0 : (push - Math.signum(push) * friction) / kv;
                speed += (goal - speed) * dt / 0.06;
                if (stuck && Math.abs(speed) < 1e-4 * top) speed = 0;
                at += speed * dt;
                if (at <= 0 && speed < 0 || at >= top && speed > 0) speed = 0;
                at = Math.max(0, Math.min(top, at));
                if (at >= top && volts > 1.2) againstTheTop += dt;
            }
        }

        double ticks() {
            if (throwing) throw new IllegalStateException("team code error");
            return silent ? Double.NaN : dead ? deadTicks : Math.floor((at - offset) * ticksPerUnit);
        }

        double ticksPerS() {
            return silent ? Double.NaN : dead ? 0 : speed * ticksPerUnit;
        }

        void die() {
            deadTicks = ticks();
            dead = true;
        }

        void drive(double v) {
            volts = silent ? 0 : v;
        }
    }

    private static final class LiftPlant extends Plant implements Lift.LiftIO {
        LiftPlant() {
            super(0.3, 25.5, 114.4);
        }

        @Override
        double weight() {
            return 0.6;
        }

        @Override
        public double positionTicks() {
            return ticks();
        }

        @Override
        public double velocityTicksPerSec() {
            return ticksPerS();
        }

        @Override
        public boolean limitPressed() {
            return !silent && !switchBroken && at <= 0.02;
        }

        @Override
        public double batteryVolts() {
            return 12.5;
        }

        @Override
        public void setPower(double power) {
            drive(power * 12.5);
        }
    }

    private static final class ArmPlant extends Plant implements Arm.ArmIO {
        ArmPlant() {
            super(0.02, 185, 3.96);
        }

        @Override
        double weight() {
            return 0.9 * Math.cos(Math.toRadians(at - 30));
        }

        @Override
        public void updateInputs(Arm.ArmInputs inputs) {
            inputs.positionTicks = ticks();
            inputs.velocityTicks = ticksPerS();
            inputs.batteryVolts = 12.5;
            inputs.limitPressed = !silent && !switchBroken && at <= 0.2;
        }

        @Override
        public void setVolts(double v) {
            drive(v);
        }
    }

    private final ExampleConstants constants = new ExampleConstants();
    private final SuperstructureTest.Clock clock = new SuperstructureTest.Clock();
    private LiftPlant liftPlant;
    private ArmPlant armPlant;
    private Lift lift;
    private Arm arm;
    private Superstructure s;
    /** Where the arm was when the claw let go; NaN while it holds. */
    private double releasedAtDeg;
    private double releasedAtIn;
    /** The most that the arm was out while the lift was down, in degrees past ARM_IN_DEG. */
    private double clash;
    /** The order's height, below which the arm must be in. */
    private double upIn;

    @Before
    public void setUp() {
        constants.install();
        RobotConstants.Mechanisms.Lift.ENABLED = true;
        RobotConstants.Mechanisms.Arm.ENABLED = true;
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        KineticCommands.setClock(clock);
        build(0, 0);
    }

    @After
    public void tearDown() {
        Lift.forgetZero();
        Arm.forgetZero();
        KineticCommands.setClock(null);
        constants.restore();
    }

    private void build(double liftIn, double armDeg) {
        Lift.forgetZero();
        Arm.forgetZero();
        liftPlant = new LiftPlant();
        armPlant = new ArmPlant();
        liftPlant.at = liftIn;
        armPlant.at = armDeg;
        newOpMode();
    }

    private void newOpMode() {
        newOpMode(LIFT_UP_IN);
    }

    private void newOpMode(double liftUpIn) {
        upIn = liftUpIn;
        LiftArmOrder order = new LiftArmOrder(ARM_IN_DEG, liftUpIn);
        lift = order.lift(liftPlant);
        arm = order.arm(armPlant);
        s = new Superstructure(lift, arm, null, null, null, new Claw(new SuperstructureTest.FakeClawIO()));
        releasedAtDeg = Double.NaN;
        clash = 0;
    }

    private void step() {
        clock.now += DT;
        boolean before = s.released();
        s.updateMechanisms();
        s.update();
        if (!before && s.released()) {
            releasedAtDeg = armPlant.at;
            releasedAtIn = liftPlant.at;
        }
        liftPlant.step();
        armPlant.step();
        if (liftPlant.at < upIn - 0.5) clash = Math.max(clash, armPlant.at - ARM_IN_DEG);
    }

    private void run(double seconds) {
        for (double t = 0; t < seconds; t += DT) step();
    }

    /** Runs the command as an auto does; how many seconds it took. */
    private double run(KineticCommand c) {
        c.initialize();
        double t = 0;
        do {
            step();
            t += DT;
        } while (!c.isFinished() && t < 30);
        return t;
    }

    private void runUntilTheArmIsAt(double degrees, boolean up) {
        for (int i = 0; i < 500 && (up ? armPlant.at < degrees : armPlant.at > degrees); i++) step();
        assertEquals("on its way", degrees, armPlant.at, 15);
    }

    /** With the gains of a tuned arm, so friction does not hold it outside its tolerance. */
    private void tuned() {
        RobotConstants.Mechanisms.Arm.KP = 0.2;
    }

    private void homedAndScored() {
        run(3);
        assertTrue(lift.isHomed() && arm.isHomed());
        s.score();
        run(5);
        assertEquals(22, liftPlant.at, 0.6);
        assertEquals(120, armPlant.at, 5);
        assertEquals(s.problem(), "", s.problem());
    }

    @Test
    public void atStartTheArmHomesFirst() {
        for (int limits = 0; limits < 2; limits++) {
            RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = limits == 0;
            RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = limits == 0;
            build(10, 90);
            for (int i = 0; i < 500 && !arm.isHomed(); i++) {
                step();
                if (!arm.isHomed()) assertEquals("the lift waits", 0, liftPlant.volts, 0);
            }
            run(6);
            assertTrue(lift.isHomed() && arm.isHomed());
            assertEquals(0, liftPlant.at, 0.1);
            assertEquals(0, armPlant.at, 0.5);
            assertEquals("", s.problem());
        }
    }

    @Test
    public void scoreLetsGoOnlyWithTheArmOut() {
        tuned();
        for (int kind = 0; kind < 3; kind++) { // a button, an auto, and a button at START
            build(0, 0);
            if (kind < 2) run(3);
            if (kind == 1) run(s.command(State.SCORE));
            else s.score();
            run(6);
            assertEquals("kind " + kind, 120, releasedAtDeg, 2.5);
            assertEquals(22, releasedAtIn, 0.6);
            assertTrue("clash " + clash, clash <= 0);
        }
    }

    /** A height that the lift never reaches: the arm waits, and the claw must not open with the arm down. */
    @Test
    public void scoreDoesNotLetGoWhileTheArmWaits() {
        tuned();
        newOpMode(23);
        run(3);
        s.score();
        run(10);
        assertTrue(lift.atTarget());
        assertEquals(RobotConstants.Mechanisms.Arm.STOW_DEG, armPlant.at, 2);
        assertFalse(s.released());
    }

    /** With the shipped gains, friction holds the arm at about 3 degrees, outside its tolerance. The lift must still come down. */
    @Test
    public void stowBringsTheLiftDownAfterTheArm() {
        for (int gains = 0; gains < 2; gains++) {
            if (gains == 1) tuned();
            for (double friction = 0; friction < 0.35; friction += 0.05) {
                build(0, 0);
                armPlant.friction = liftPlant.friction = friction;
                run(3);
                s.score();
                run(5);
                s.stow();
                run(5);
                String at = "friction " + friction + ": lift " + liftPlant.at + ", arm " + armPlant.at;
                assertTrue(at, liftPlant.at < 1.5 && armPlant.at < ARM_IN_DEG);
                assertTrue(at + ", clash " + clash, clash <= 0);
                assertEquals(at, "", s.problem());
            }
        }
    }

    /** Also while the arm just starts to swing out: it is still in, but it is on its way. */
    @Test
    public void stowAtAnyMomentWaitsForTheArm() {
        for (double after = 0; after < 3; after += 0.04) {
            build(0, 0);
            run(2);
            s.score();
            run(after);
            s.stow();
            run(4);
            assertTrue(after + " s after SCORE: clash " + clash, clash <= 0);
            assertTrue("lift " + liftPlant.at, liftPlant.at < 1.5);
        }
    }

    /** SCORE again while the lift is still falling: it is above the limit, but it needs some way to stop. */
    @Test
    public void scoreOnTheWayDownWaitsForTheLift() {
        tuned();
        for (int back = 0; back < 2; back++) { // STOW, and INTAKE
            for (double after = 0.5; after < 2.5; after += DT) {
                build(0, 0);
                newOpMode(12);
                run(3);
                s.score();
                run(4);
                if (back == 0) s.stow();
                else s.intake();
                run(after);
                s.score();
                run(3);
                assertTrue(back + ", " + after + " s: clash " + clash, clash <= 0);
            }
        }
    }

    @Test
    public void withOnlyOneOfTheTwoNothingWaits() {
        tuned();
        for (int only = 0; only < 2; only++) {
            RobotConstants.Mechanisms.Lift.ENABLED = only == 0;
            RobotConstants.Mechanisms.Arm.ENABLED = only == 1;
            build(0, 0);
            if (only == 0) arm = null;
            else lift = null;
            s = new Superstructure(lift, arm, null, null, null, new Claw(new SuperstructureTest.FakeClawIO()));
            run(3);
            s.score();
            run(5);
            assertEquals("", s.problem());
            if (only == 0) assertEquals(22, liftPlant.at, 0.6);
            else assertEquals(120, armPlant.at, 5);
        }
    }

    @Test
    public void rehomeBringsTheArmInWhileTheLiftHoldsItsHeight() {
        homedAndScored();
        s.rehome();
        for (int i = 0; i < 500 && !arm.isHomed(); i++) {
            step();
            assertTrue("the lift holds: " + liftPlant.at, liftPlant.at > LIFT_UP_IN);
        }
        run(6);
        assertTrue(lift.isHomed() && arm.isHomed());
        assertEquals(0, liftPlant.at, 0.1);
        assertTrue("clash " + clash, clash <= 0);
        s.score();
        run(5);
        assertEquals(120, armPlant.at, 5);
        assertTrue("clash " + clash, clash <= 0);
    }

    /** The lift's hub starts again, its count becomes impossible, or its code fails: the arm comes in, and nothing pushes on. */
    @Test
    public void theArmComesInWhenTheLiftFails() {
        for (int fault = 0; fault < 3; fault++) {
            build(0, 0);
            run(3);
            s.score();
            runUntilTheArmIsAt(60, true);
            if (fault == 0) {
                liftPlant.silent = true;
                run(0.2);
                liftPlant.silent = false;
                liftPlant.offset = liftPlant.at;
            } else if (fault == 1) {
                liftPlant.dead = true;
                liftPlant.deadTicks = -3000;
            } else {
                liftPlant.throwing = true;
            }
            for (double t = 0; t < 12; t += DT) {
                step();
                if (!lift.isHomed()) assertTrue("fault " + fault + ", no push up without a zero", liftPlant.volts <= 0);
                if (!lift.isHomed() && armPlant.at > ARM_IN_DEG) {
                    assertEquals("fault " + fault + ", it waits for the arm", 0, liftPlant.volts, 0);
                }
                if (liftPlant.at < 15) assertNotSame("fault " + fault, Arm.Setpoint.SCORE, arm.setpoint());
            }
            String at = "fault " + fault + ": lift " + liftPlant.at + ", arm " + armPlant.at + " at " + armPlant.volts + " V";
            assertEquals(at, 0, armPlant.againstTheTop, 0);
            assertTrue(at, Double.isNaN(releasedAtDeg));
            if (fault == 0) {
                assertEquals("it homes, then it goes on\n" + at, 120, armPlant.at, 5);
                assertEquals(at, 22, liftPlant.at, 0.6);
            } else {
                assertTrue(at, armPlant.at < ARM_IN_DEG && Math.abs(armPlant.volts) < 1.2);
                assertEquals(at, 0, liftPlant.volts, 0);
                assertTrue(at, s.problem().startsWith("Lift: "));
            }
        }
    }

    /** Nobody knows where the arm is, so the lift keeps its height, also after STOW. After a repair, rehome helps. */
    @Test
    public void theLiftHoldsItsHeightWhenTheArmFails() {
        for (int fault = 0; fault < 3; fault++) { // a dead encoder, and code that fails on the way or before it
            build(0, 0);
            run(3);
            s.score();
            if (fault < 2) runUntilTheArmIsAt(25, true);
            if (fault == 0) armPlant.die();
            else armPlant.throwing = true;
            run(10);
            assertTrue(s.problem(), s.problem().startsWith("Arm: "));
            assertEquals("no power", 0, armPlant.volts, 0);
            assertTrue("no release", Double.isNaN(releasedAtDeg));
            double took = run(s.command(State.STOW));
            assertEquals("the auto goes on", RobotConstants.Auto.COMMAND_TIMEOUT_S, took, 0.1);
            run(5);
            assertEquals("fault " + fault, 22, liftPlant.at, 0.6);

            armPlant.dead = false;
            armPlant.throwing = false;
            s.rehome();
            run(8);
            assertEquals("", s.problem());
            assertEquals(0, liftPlant.at, 0.1);
            assertEquals(0, armPlant.at, 0.5);
        }
    }

    @Test
    public void anArmThatCannotHomeKeepsTheLiftOff() {
        build(10, 90);
        armPlant.dead = true;
        armPlant.switchBroken = true;
        for (int i = 0; i < 500; i++) {
            step();
            if (i == 200) s.score();
            assertEquals(0, liftPlant.volts, 0);
        }
        assertTrue(s.problem(), s.problem().startsWith("Arm: homing failed"));
    }

    /** The count of the lift is right again in TeleOp, or not: the arm that the Auto left up comes in first. */
    @Test
    public void teleOpGoesOnWhereTheAutoStopped() {
        for (int slid = 0; slid < 2; slid++) {
            build(0, 0);
            homedAndScored();
            s.stop();
            if (slid == 1) liftPlant.at -= 4; // farther than the zero may move between two OpModes
            newOpMode();
            run(1);
            assertEquals("nothing moves up by itself", true, liftPlant.volts <= 0 && armPlant.volts <= 0);
            s.stow();
            for (int i = 0; i < 500 && armPlant.at > ARM_IN_DEG; i++) {
                step();
                assertTrue("the lift gets no push down", liftPlant.volts >= 0);
            }
            run(6);
            assertTrue("slid " + slid + ": " + liftPlant.at, liftPlant.at < 1.5 && lift.isHomed());
        }
    }

    /** An auto that ends with an error: both hold their place, and nothing homes later. */
    @Test
    public void holdStillHoldsBoth() {
        homedAndScored();
        s.stow();
        runUntilTheArmIsAt(60, false);
        s.holdStill();
        run(5);
        assertEquals(22, liftPlant.at, 0.6);
        assertEquals(60, armPlant.at, 25);
        s.rehome();
        run(0.1);
        s.holdStill();
        run(5);
        assertEquals("the lift stays up", 22, liftPlant.at, 1);
    }

    /** The code in the guide is the code that is tested here. After you moved the file, change it as you like. */
    @Test
    public void theGuideShowsThisCode() {
        File file = TemplateAssets.file("TeamCode/src/test/java/" + LiftArmOrder.class.getName().replace('.', '/') + ".java");
        assumeTrue("the team moved the file", file.isFile() && TemplateAssets.isUnsetTemplate());
        String code = TemplateAssets.read(file).replaceAll("(?m)^ +", "");
        String guide = TemplateAssets.read(TemplateAssets.file("docs/TUNING.md"));
        String[] blocks = guide.split("```java\n");
        int found = 0;
        for (int i = 1; i < blocks.length; i++) {
            String block = blocks[i].substring(0, blocks[i].indexOf("```"));
            if (!block.contains("super.update()")) continue;
            assertTrue(block, code.contains(block.replaceAll("(?m)^ +", "")));
            found++;
        }
        assertEquals("the lift's and the arm's update()", 2, found);
        String robot = TemplateAssets.read(TemplateAssets.file("TeamCode/src/main/java/"
                + Robot.class.getName().replace('.', '/') + ".java"));
        for (String line : new String[]{"return new Lift(hardwareMap);", "return new Arm(hardwareMap);"}) {
            assertTrue(line, robot.contains(line) && guide.contains("`" + line + "`"));
        }
        assertFalse(code.contains("\t"));
    }
}
