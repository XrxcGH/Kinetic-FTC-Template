// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;

import org.firstinspires.ftc.teamcode.Superstructure.State;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/** The superstructure when a mechanism breaks: an auto goes on, a piece is not dropped, and only the broken one stops. */
public class SuperstructureFaultTest {
    private static final double DT = 0.02;

    /** A lift that follows its motor, with a switch at the bottom that can be broken. */
    private static final class FakeLiftIO implements Lift.LiftIO {
        double ticks;
        double velocity;
        double power;
        double ticksPerSecAtFullPower = 12000;
        boolean switchBroken;
        boolean throwing;
        boolean stuck;

        void step() {
            double before = ticks;
            if (!stuck) ticks = Math.max(0, ticks + power * ticksPerSecAtFullPower * DT);
            velocity = (ticks - before) / DT;
        }

        @Override
        public double positionTicks() {
            if (throwing) throw new IllegalStateException("team code error");
            return ticks;
        }

        @Override
        public double velocityTicksPerSec() {
            return velocity;
        }

        @Override
        public boolean limitPressed() {
            return ticks <= 0 && !switchBroken;
        }

        @Override
        public double batteryVolts() {
            return 12;
        }

        @Override
        public void setPower(double p) {
            power = p;
        }
    }

    private final ExampleConstants constants = new ExampleConstants();
    private final SuperstructureTest.Clock clock = new SuperstructureTest.Clock();
    private FakeLiftIO liftIO;
    private SuperstructureTest.FakeClawIO clawIO;
    private SuperstructureTest.FakeIntakeIO intakeIO;
    private Claw claw;
    private Superstructure s;

    @Before
    public void setUp() {
        constants.install();
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.TICKS_PER_IN = 114.4;
        RobotConstants.Mechanisms.Lift.TOLERANCE_IN = 0.5;
        RobotConstants.Mechanisms.Lift.MAX_IN = 25;
        RobotConstants.Mechanisms.Lift.SCORE_IN = 22;
        RobotConstants.Mechanisms.Lift.STOW_IN = 0.5;
        RobotConstants.Mechanisms.Lift.KG = 0; // the fake lift weighs nothing
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        KineticCommands.setClock(clock);
        Lift.forgetZero();
        liftIO = new FakeLiftIO();
        clawIO = new SuperstructureTest.FakeClawIO();
        intakeIO = new SuperstructureTest.FakeIntakeIO();
        claw = new Claw(clawIO);
        s = new Superstructure(new Lift(liftIO), null, null, null, new Intake(intakeIO), claw);
    }

    @After
    public void tearDown() {
        Lift.forgetZero();
        KineticCommands.setClock(null);
        constants.restore();
    }

    private void step() {
        clock.now += DT;
        s.updateMechanisms();
        s.update();
        liftIO.step();
    }

    /** Runs the command as an auto does; how many seconds it took, or 1000 when it never finished. */
    private double run(KineticCommand c) {
        c.initialize();
        for (double t = 0; t < 30; t += DT) {
            step();
            c.execute();
            if (c.isFinished()) {
                c.end(false);
                return t;
            }
        }
        return 1000;
    }

    @Test
    public void aHealthyLiftStowsAndScores() {
        assertTrue(run(s.command(State.STOW)) < 3);
        assertEquals("", s.problem());
        assertTrue(run(s.command(State.SCORE)) < 4);
        assertTrue(s.released());
        assertSame(Claw.Setpoint.OPEN, claw.setpoint());
    }

    @Test
    public void stowDoesNotWaitForALiftWhoseHomingFailed() {
        liftIO.switchBroken = true;
        assertTrue("the auto goes on", run(s.command(State.STOW)) < 3);
        assertTrue(s.problem(), s.problem().startsWith("Lift: homing failed"));
        assertEquals(0, liftIO.power, 0);
    }

    @Test
    public void scoreKeepsThePieceWhenTheLiftIsOff() {
        liftIO.switchBroken = true;
        assertTrue(run(s.command(State.SCORE)) < 3);
        for (int i = 0; i < 500; i++) step();
        assertFalse(s.released());
        assertSame("the claw stays closed", Claw.Setpoint.CLOSED, claw.setpoint());
    }

    @Test
    public void aCommandThatNeverArrivesTimesOutAndDoesNotReleaseLater() {
        run(s.command(State.STOW));
        liftIO.ticksPerSecAtFullPower = 400; // moves, but far too slowly
        double took = run(s.command(State.SCORE));
        assertEquals(RobotConstants.Auto.COMMAND_TIMEOUT_S, took, 0.1);
        liftIO.ticksPerSecAtFullPower = 12000;
        for (int i = 0; i < 200; i++) step();
        assertFalse("too late: the auto drives on", s.released());
    }

    @Test
    public void scoreWithoutAClawSaysOnceThatNothingLetsGo() {
        final int[] lines = {0};
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (msg.contains("nothing lets go of the piece")) lines[0]++;
            }
        });
        try {
            run(s.command(State.SCORE));
            assertEquals("the claw lets go", 0, lines[0]);
            s = new Superstructure(new Lift(liftIO), null, null, null, new Intake(intakeIO), null);
            for (int i = 0; i < 2; i++) {
                run(s.command(State.STOW));
                run(s.command(State.SCORE));
            }
            assertEquals(1, lines[0]);
        } finally {
            KineticCore.get().setLogSink(null);
        }
    }

    /** The robot missed the piece, or the sensor came loose: the auto must go on. */
    @Test
    public void intakeAndEjectGiveUpToo() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        RobotConstants.Auto.COMMAND_TIMEOUT_S = 2;
        intakeIO.distanceCm = 50; // no piece comes
        step();
        assertEquals(2, run(s.command(State.INTAKE)), 0.1);
        assertTrue("the rollers keep running", intakeIO.power > 0);
        intakeIO.distanceCm = 0; // the piece is stuck
        step();
        assertEquals(2, run(s.command(State.EJECT)), 0.1);
    }

    /** An arm that follows its volts, with a switch at the bottom. */
    private static final class FakeArmIO implements Arm.ArmIO {
        double ticks;
        double velocity;
        double volts;
        boolean switchBroken;

        void step() {
            double before = ticks;
            ticks = Math.max(0, ticks + volts * 20 * RobotConstants.Mechanisms.Arm.TICKS_PER_DEG * DT);
            velocity = (ticks - before) / DT;
        }

        @Override
        public void updateInputs(Arm.ArmInputs inputs) {
            inputs.positionTicks = ticks;
            inputs.velocityTicks = velocity;
            inputs.batteryVolts = 12;
            inputs.limitPressed = ticks <= 0 && !switchBroken;
            inputs.motorVolts = volts;
        }

        @Override
        public void setVolts(double v) {
            volts = v;
        }
    }

    /** A turret that follows its motor. */
    private static final class FakeTurretIO implements Turret.TurretIO {
        double ticks;
        double velocity;
        double power;

        void step() {
            velocity = power * 200 * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
            ticks += velocity * DT;
        }

        @Override
        public double positionTicks() {
            return ticks;
        }

        @Override
        public double velocityTicksPerSec() {
            return velocity;
        }

        @Override
        public double batteryVolts() {
            return 12;
        }

        @Override
        public void setPower(double p) {
            power = p;
        }
    }

    private void armLimits() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Arm.KG = 0; // the fake arm weighs nothing
        Arm.forgetZero();
        Turret.forgetZero();
    }

    /** After an auto error, an arm and a turret on their way must stay where they are now. */
    @Test
    public void holdStillStopsAnArmAndATurretOnTheirWay() {
        armLimits();
        FakeArmIO armIO = new FakeArmIO();
        FakeTurretIO turretIO = new FakeTurretIO();
        Arm arm = new Arm(armIO);
        Turret turret = new Turret(turretIO);
        s = new Superstructure(null, arm, null, turret, null, null);
        for (int i = 0; i < 100; i++) {
            step();
            armIO.step();
            turretIO.step();
        }
        assertTrue(arm.isHomed());
        s.score();
        turret.aim(60);
        for (int i = 0; i < 500 && (arm.position() < 40 || turret.position() < 20); i++) {
            step();
            armIO.step();
            turretIO.step();
        }
        assertEquals(s.problem(), "", s.problem());
        double armAt = arm.position();
        double turretAt = turret.position();
        assertTrue("on their way: " + armAt + ", " + turretAt, armAt >= 40 && armAt < 100 && turretAt >= 20);
        s.holdStill();
        assertEquals(armAt, arm.goal(), 1e-6);
        assertEquals(turretAt, turret.goal(), 1e-6);
        for (int i = 0; i < 200; i++) {
            step();
            armIO.step();
            turretIO.step();
        }
        assertEquals(armAt, arm.position(), 12);
        assertEquals(turretAt, turret.position(), 12);
        Arm.forgetZero();
        Turret.forgetZero();
    }

    @Test
    public void holdStillStopsTheIntake() {
        s.intake();
        step();
        assertTrue("running", intakeIO.power != 0);
        s.holdStill();
        assertEquals(0, intakeIO.power, 0);
    }

    @Test
    public void holdStillGivesAFailedTurretNoNewGoal() {
        Turret.forgetZero();
        FakeTurretIO turretIO = new FakeTurretIO();
        Turret turret = new Turret(turretIO);
        s = new Superstructure(null, null, null, turret, null, null);
        step();
        turretIO.ticks = 1e6; // no turret turns that far, so its zero is wrong
        for (int i = 0; i < 20; i++) step();
        assertTrue(turret.problem() != null);
        s.holdStill();
        assertTrue("" + turret.goal(), Double.isNaN(turret.goal()));
        Turret.forgetZero();
    }

    @Test
    public void rehomeStartsTheArmAndTheFlywheelAgain() {
        armLimits();
        FakeArmIO armIO = new FakeArmIO();
        armIO.switchBroken = true;
        final double[] spin = new double[2]; // the wheel's speed, and the power
        Flywheel flywheel = new Flywheel(new Flywheel.FlywheelIO() {
            @Override
            public double positionTicks() {
                return 0;
            }

            @Override
            public double velocityTicksPerSec() {
                return spin[0];
            }

            @Override
            public double batteryVolts() {
                return 12;
            }

            @Override
            public void setPower(double power) {
                spin[1] = power;
            }
        });
        s = new Superstructure(null, new Arm(armIO), flywheel, null, null, null);
        flywheel.spinRpm(3000);
        for (int i = 0; i < 500; i++) step(); // neither encoder counts
        assertTrue(s.problem(), s.problem().contains("Arm: ") && s.problem().contains("Flywheel: "));
        assertEquals(0, armIO.volts, 0);
        assertEquals(0, spin[1], 0);
        s.rehome();
        assertEquals("", s.problem());
        flywheel.spinRpm(3000);
        step();
        step();
        assertTrue("the arm homes again", armIO.volts < 0);
        assertTrue("the flywheel spins again", spin[1] > 0);
        Arm.forgetZero();
    }

    @Test
    public void aMechanismWhoseCodeThrowsStopsAndTheOthersGoOn() {
        run(s.command(State.STOW));
        s.score();
        for (int i = 0; i < 10; i++) step();
        assertTrue("the lift moves", liftIO.power > 0);
        liftIO.throwing = true;
        step();
        assertEquals(0, liftIO.power, 0);
        assertTrue(s.problem(), s.problem().contains("Lift: switched off: its code failed"));
        s.eject();
        step();
        assertTrue("the intake still runs", Math.abs(intakeIO.power) > 0);

        liftIO.throwing = false;
        for (int i = 0; i < 50; i++) step();
        assertEquals("it does not start again by itself", 0, liftIO.power, 0);
        s.rehome();
        assertEquals("", s.problem());
        assertEquals("rehome stops the others", 0, intakeIO.power, 0);
        step();
        assertTrue("homing moves down", liftIO.power < 0);
    }
}
