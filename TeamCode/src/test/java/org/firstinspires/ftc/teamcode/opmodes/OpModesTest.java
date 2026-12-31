// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticProject;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;
import com.kinetic.ftc.KineticAutoOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.firstinspires.ftc.teamcode.RobotConstants.Button;
import org.firstinspires.ftc.teamcode.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIO;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.drive.TankDrive;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionIO;
import org.firstinspires.ftc.teamcode.util.GamepadEdges;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * The OpModes: their Driver Station names, the TeleOp's driver and operator bindings from RobotConstants.Controls with
 * the library's drive mode and heading, the operator's gamepad (Controls.OPERATOR_GAMEPAD), the Auto's chooser
 * defaults from RobotConstants.Auto and Field.ALLIANCE, and the Vision check's pointer and tag list.
 */
public class OpModesTest {
    private static final double EPS = 1e-9;

    /** Buttons the test holds down. */
    static final class FakeButtons implements GamepadEdges.Source {
        final Set<Button> down = new HashSet<Button>();

        @Override
        public boolean isDown(Button button) {
            return down.contains(button);
        }
    }

    /** Four wheels that remember their powers. */
    static final class FakeDriveIO implements DriveIO {
        final double[] powers = new double[4];

        @Override
        public void setPowers(double fl, double fr, double bl, double br) {
            powers[0] = fl;
            powers[1] = fr;
            powers[2] = bl;
            powers[3] = br;
        }

        @Override
        public void readVelocities(double[] out) {
            for (int i = 0; i < 4; i++) out[i] = 0;
        }

        @Override
        public double batteryVolts() {
            return 12;
        }
    }

    private double now = 100;
    private final KineticClock clock = new KineticClock() {
        @Override
        public double nowS() {
            return now;
        }
    };
    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        constants.install();
        KineticCommands.setClock(clock);
        Kinetic.setAlliance(null);
    }

    @After
    public void tearDown() {
        KineticCommands.setClock(null);
        constants.restore();
        Kinetic.setAlliance(null);
        Kinetic.setDriveMode(Kinetic.DriveMode.ROBOT);
    }

    /** Or a wrong value of the team could pass the tests that run after this one. */
    @Test
    public void theTeamsValuesComeBack() {
        tearDown(); // the team's values are back from here on
        int gamepad = RobotConstants.Controls.OPERATOR_GAMEPAD;
        boolean field = RobotConstants.Drive.FIELD_CENTRIC;
        RobotConstants.Alliance alliance = RobotConstants.Field.ALLIANCE;
        try {
            RobotConstants.Controls.OPERATOR_GAMEPAD = 3;
            RobotConstants.Drive.FIELD_CENTRIC = false;
            RobotConstants.Field.ALLIANCE = RobotConstants.Alliance.BLUE;
            setUp();
            tearDown();
            assertEquals(3, RobotConstants.Controls.OPERATOR_GAMEPAD);
            assertFalse(RobotConstants.Drive.FIELD_CENTRIC);
            assertSame(RobotConstants.Alliance.BLUE, RobotConstants.Field.ALLIANCE);
        } finally {
            RobotConstants.Controls.OPERATOR_GAMEPAD = gamepad;
            RobotConstants.Drive.FIELD_CENTRIC = field;
            RobotConstants.Field.ALLIANCE = alliance;
        }
    }

    // ------------------------------------------------------------------------------------------------ names

    @Test
    public void theDriverStationNames() {
        TeleOp teleOp = TeleOpMain.class.getAnnotation(TeleOp.class);
        assertNotNull(teleOp);
        assertEquals("TeleOp", teleOp.name());

        Autonomous auto = AutoMain.class.getAnnotation(Autonomous.class);
        assertNotNull(auto);
        assertEquals("Auto", auto.name());
        assertEquals("the Driver Station selects it after the Auto", teleOp.name(), auto.preselectTeleOp());
        assertTrue("runs Auto Builder autos", KineticAutoOpMode.class.isAssignableFrom(AutoMain.class));

        TeleOp check = VisionCheck.class.getAnnotation(TeleOp.class);
        assertNotNull(check);
        assertEquals("Vision check", check.name());
        assertEquals("Diagnostics", check.group());
    }

    @Test
    public void aDefaultAutoThatIsNotOnTheRobotIsNamed() {
        String[] autos = {"Drive", "Square"};
        assertEquals(null, AutoMain.defaultAutoProblem("", autos));
        assertEquals(null, AutoMain.defaultAutoProblem("Square", autos));
        String problem = AutoMain.defaultAutoProblem("Sqare", autos);
        assertTrue(problem, problem.contains("\"Sqare\"") && problem.contains("START runs nothing"));
        assertNotNull(AutoMain.defaultAutoProblem("Drive", null));
    }

    /** Fails after a typing mistake in DEFAULT_AUTO, or after an auto was renamed. */
    @Test
    public void theDefaultAutoIsInTheProject() {
        String auto = RobotConstants.Auto.DEFAULT_AUTO;
        assertTrue("Auto.DEFAULT_AUTO is \"" + auto + "\", but there is no autos/" + auto + ".kauto", auto.isEmpty()
                || TemplateAssets.asset("autos/" + auto + ".kauto").isFile());
    }

    @Test
    public void theVisionCheckPointsToKineticsChecks() {
        assertTrue(VisionCheck.ROBOT_CHECK.contains("Hardware > Robot health"));
        assertTrue(VisionCheck.ROBOT_CHECK.contains("Device Tester"));
    }

    @Test
    public void theVisionCheckListsTheTagsInView() {
        VisionIO.Inputs in = new VisionIO.Inputs();
        assertEquals("none", VisionCheck.tags(in));
        in.valid = true;
        in.tagCount = 1; // a group of tags: no id
        assertEquals("1 tag", VisionCheck.tags(in));
        in.tagCount = 0;
        in.valid = true;
        in.addTag(12);
        assertEquals("1 tag: 12", VisionCheck.tags(in));
        in.addTag(14);
        assertEquals("2 tags: 12, 14", VisionCheck.tags(in));
    }

    // ------------------------------------------------------------------------------------------------ TeleOp

    private GamepadEdges edges(FakeButtons buttons) {
        return new GamepadEdges(buttons, clock);
    }

    private void tick(GamepadEdges e) {
        now += 0.02;
        e.update();
    }

    @Test
    public void theOperatorButtonsRunTheSuperstructure() {
        Intake intake = new Intake(new Intake.IntakeIO() {
            @Override
            public void setPower(double power) {
            }

            @Override
            public double pieceDistanceCm() {
                return Double.NaN;
            }

            @Override
            public double batteryVolts() {
                return 12;
            }
        });
        Claw claw = new Claw(new Claw.ClawIO() {
            @Override
            public void setPosition(double position) {
            }
        });
        Superstructure s = new Superstructure(null, null, null, null, intake, claw);
        FakeButtons buttons = new FakeButtons();
        GamepadEdges operator = edges(buttons);
        tick(operator);

        buttons.down.add(RobotConstants.Controls.OPERATOR_INTAKE);
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame(Superstructure.State.INTAKE, s.state());
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame("one press, one command", Superstructure.State.INTAKE, s.state());
        buttons.down.clear();

        buttons.down.add(RobotConstants.Controls.OPERATOR_SCORE);
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame(Superstructure.State.SCORE, s.state());
        buttons.down.clear();

        buttons.down.add(RobotConstants.Controls.OPERATOR_EJECT);
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame("eject while held", Superstructure.State.EJECT, s.state());
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame(Superstructure.State.EJECT, s.state());
        buttons.down.clear();
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame("stow on release", Superstructure.State.STOW, s.state());

        s.intake();
        buttons.down.add(RobotConstants.Controls.OPERATOR_STOW);
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame(Superstructure.State.STOW, s.state());
    }

    /** Eject stows on release only while it still ejects: a command given meanwhile stays. */
    @Test
    public void releasingEjectAfterAnotherCommandKeepsThatCommand() {
        Claw claw = new Claw(new Claw.ClawIO() {
            @Override
            public void setPosition(double position) {
            }
        });
        Superstructure s = new Superstructure(null, null, null, null, null, claw);
        FakeButtons buttons = new FakeButtons();
        GamepadEdges operator = edges(buttons);
        tick(operator);
        buttons.down.add(RobotConstants.Controls.OPERATOR_EJECT);
        tick(operator);
        TeleOpMain.operate(operator, s);
        buttons.down.add(RobotConstants.Controls.OPERATOR_SCORE);
        tick(operator);
        TeleOpMain.operate(operator, s);
        buttons.down.remove(RobotConstants.Controls.OPERATOR_EJECT);
        tick(operator);
        TeleOpMain.operate(operator, s);
        assertSame(Superstructure.State.SCORE, s.state());
    }

    @Test
    public void operatorGamepadOnePutsTheOperatorOnTheDriversGamepad() {
        FakeButtons pad1 = new FakeButtons();
        FakeButtons pad2 = new FakeButtons();
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        assertSame(pad2, TeleOpMain.operatorGamepad(pad1, pad2));
        RobotConstants.Controls.OPERATOR_GAMEPAD = 1;
        assertSame(pad1, TeleOpMain.operatorGamepad(pad1, pad2));

        // The default driver and operator buttons are apart, so one person can use both sets on gamepad 1.
        Set<Button> driverButtons = new HashSet<Button>(Arrays.asList(RobotConstants.Controls.DRIVER_SLOW_MODE,
                RobotConstants.Controls.DRIVER_RESET_HEADING, RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC));
        for (Button b : new Button[]{RobotConstants.Controls.OPERATOR_INTAKE, RobotConstants.Controls.OPERATOR_EJECT,
                RobotConstants.Controls.OPERATOR_SCORE, RobotConstants.Controls.OPERATOR_STOW,
                RobotConstants.Controls.OPERATOR_REHOME, RobotConstants.Controls.OPERATOR_TURRET_ZERO}) {
            assertFalse(b + " is both a driver and an operator button", driverButtons.contains(b));
        }

        // One person on gamepad 1: an operator press runs the superstructure and leaves the drive mode alone.
        RobotConstants.Drive.FIELD_CENTRIC = false;
        Kinetic.setDriveMode(Kinetic.DriveMode.ROBOT);
        Superstructure s = new Superstructure(null, null, null, null, null, new Claw(new Claw.ClawIO() {
            @Override
            public void setPosition(double position) {
            }
        }));
        GamepadEdges driver = edges(pad1);
        GamepadEdges operator = edges(TeleOpMain.operatorGamepad(pad1, pad2));
        Drive drive = new MecanumDrive(new FakeDriveIO(), null, KineticProject.defaults(), null);
        tick(driver);
        tick(operator);
        pad1.down.add(RobotConstants.Controls.OPERATOR_SCORE);
        tick(driver);
        tick(operator);
        assertSame(Kinetic.DriveMode.ROBOT, TeleOpMain.drive(driver, drive, false, 0, 0, 0, 0));
        TeleOpMain.operate(operator, s);
        assertSame(Superstructure.State.SCORE, s.state());
    }

    @Test
    public void theDriverSticksButtonsAndSlowMode() {
        RobotConstants.Drive.FIELD_CENTRIC = false;
        Kinetic.setDriveMode(Kinetic.DriveMode.ROBOT);
        FakeDriveIO io = new FakeDriveIO();
        Drive drive = new MecanumDrive(io, null, KineticProject.defaults(), null);
        FakeButtons buttons = new FakeButtons();
        GamepadEdges driver = edges(buttons);
        tick(driver);

        // left stick pushed up (the SDK reads -1): every wheel forward
        assertSame(Kinetic.DriveMode.ROBOT, TeleOpMain.drive(driver, drive, false, 0, 0, -1, 0));
        double full = io.powers[0];
        assertTrue(full > 0);
        for (int i = 1; i < 4; i++) assertEquals(full, io.powers[i], EPS);

        buttons.down.add(RobotConstants.Controls.DRIVER_SLOW_MODE);
        tick(driver);
        TeleOpMain.drive(driver, drive, false, 0, 0, -1, 0);
        assertEquals("slow mode scales the power", full * RobotConstants.Drive.SLOW_MODE_SCALE, io.powers[0], EPS);
        buttons.down.clear();

        // right stick pushed right (positive): turns clockwise, so the left wheels drive forward
        tick(driver);
        TeleOpMain.drive(driver, drive, false, 0, 0, 0, 1);
        assertTrue(io.powers[DriveIO.FRONT_LEFT] > 0);
        assertTrue(io.powers[DriveIO.FRONT_RIGHT] < 0);

        // robot-centric ignores the heading
        tick(driver);
        TeleOpMain.drive(driver, drive, false, Math.PI / 2, 0, -1, 0);
        for (int i = 0; i < 4; i++) assertEquals(full, io.powers[i], EPS);
    }

    @Test
    public void theDriverTogglesTheLibraryDriveModeAndResetsItsHeading() {
        RobotConstants.Drive.FIELD_CENTRIC = false;
        Kinetic.setDriveMode(Kinetic.DriveMode.ROBOT);
        FakeDriveIO io = new FakeDriveIO();
        Drive drive = new MecanumDrive(io, null, KineticProject.defaults(), null);
        FakeButtons buttons = new FakeButtons();
        GamepadEdges driver = edges(buttons);
        tick(driver);

        buttons.down.add(RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC);
        tick(driver);
        assertSame("the toggle switches to field-centric", Kinetic.DriveMode.FIELD,
                TeleOpMain.drive(driver, drive, false, 0, 0, 0, 0));
        assertSame("the library keeps the mode", Kinetic.DriveMode.FIELD, Kinetic.driveMode());
        tick(driver);
        assertSame("held is one press", Kinetic.DriveMode.FIELD, TeleOpMain.drive(driver, drive, false, 0, 0, 0, 0));
        buttons.down.clear();

        // reset heading at 1 rad: that heading is forward, so the stick drives the robot straight ahead
        buttons.down.add(RobotConstants.Controls.DRIVER_RESET_HEADING);
        tick(driver);
        TeleOpMain.drive(driver, drive, false, 1.0, 0, -1, 0);
        double full = io.powers[0];
        assertTrue(full > 0);
        for (int i = 1; i < 4; i++) assertEquals(full, io.powers[i], EPS);
        buttons.down.clear();

        // turned a quarter turn counterclockwise from forward: stick forward drives the robot to its right
        tick(driver);
        TeleOpMain.drive(driver, drive, false, 1.0 + Math.PI / 2, 0, -1, 0);
        assertTrue(io.powers[DriveIO.FRONT_LEFT] > 0);
        assertTrue(io.powers[DriveIO.FRONT_RIGHT] < 0);
        assertTrue(io.powers[DriveIO.BACK_LEFT] < 0);
        assertTrue(io.powers[DriveIO.BACK_RIGHT] > 0);

        buttons.down.add(RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC);
        tick(driver);
        assertSame("the toggle switches back", Kinetic.DriveMode.ROBOT, TeleOpMain.drive(driver, drive, false, 0, 0, 0, 0));
    }

    /** A tank drive takes the same driver controls: the left stick's x and the field-centric heading do nothing. */
    @Test
    public void theTankDriverIgnoresStrafeAndFieldCentric() {
        RobotConstants.Drive.FIELD_CENTRIC = true;
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
        FakeDriveIO io = new FakeDriveIO();
        Drive drive = new TankDrive(io, null, true, KineticProject.parse(
                "{\"version\":1,\"robot\":{\"drivetrain\":\"tank\"}}"), null);
        GamepadEdges driver = edges(new FakeButtons());
        tick(driver);

        // left stick pushed up, robot turned a quarter turn: a tank still drives straight ahead
        assertSame(Kinetic.DriveMode.FIELD, TeleOpMain.drive(driver, drive, false, Math.PI / 2, 0, -1, 0));
        double full = io.powers[0];
        assertTrue(full > 0);
        for (int i = 1; i < 4; i++) assertEquals(full, io.powers[i], EPS);

        // left stick pushed right only: no strafe, so no power
        tick(driver);
        TeleOpMain.drive(driver, drive, false, 0, 1, 0, 0);
        for (int i = 0; i < 4; i++) assertEquals(0, io.powers[i], EPS);

        // right stick pushed right: turns clockwise, so the left side drives forward
        tick(driver);
        TeleOpMain.drive(driver, drive, false, 0, 0, 0, 1);
        assertTrue(io.powers[DriveIO.FRONT_LEFT] > 0);
        assertTrue(io.powers[DriveIO.FRONT_RIGHT] < 0);
        assertEquals(io.powers[DriveIO.FRONT_LEFT], io.powers[DriveIO.BACK_LEFT], EPS);
        assertEquals(io.powers[DriveIO.FRONT_RIGHT], io.powers[DriveIO.BACK_RIGHT], EPS);

        // the Driver Station's Drive line says what the tank does, not the library mode
        assertEquals("robot-centric (tank)", TeleOpMain.driveLine(drive, Kinetic.DriveMode.FIELD));
        assertEquals("robot-centric (tank)", TeleOpMain.driveLine(drive, Kinetic.DriveMode.ROBOT));
    }

    @Test
    public void theDriveLineNamesTheLibraryModeOnAHolonomicDrive() {
        Drive drive = new MecanumDrive(new FakeDriveIO(), null, KineticProject.defaults(), null);
        assertEquals("field-centric", TeleOpMain.driveLine(drive, Kinetic.DriveMode.FIELD));
        assertEquals("robot-centric", TeleOpMain.driveLine(drive, Kinetic.DriveMode.ROBOT));
    }

    @Test
    public void theDefaultDriveModeIsFieldCentricConstant() {
        RobotConstants.Drive.FIELD_CENTRIC = true;
        assertSame(Kinetic.DriveMode.FIELD, TeleOpMain.defaultMode());
        RobotConstants.Drive.FIELD_CENTRIC = false;
        assertSame(Kinetic.DriveMode.ROBOT, TeleOpMain.defaultMode());
    }

    // ------------------------------------------------------------------------------------------------ Auto

    private static Object topicValue(String name) {
        Topic t = KineticCore.get().topics().get(name);
        return t == null ? null : t.value();
    }

    @Test
    public void theAutoChoosersStartOnRobotConstantsAuto() {
        RobotConstants.Auto.DEFAULT_AUTO = "Square test";
        RobotConstants.Field.ALLIANCE = RobotConstants.Alliance.BLUE;
        String[] autos = {"Drive forward and park", "Square test"};
        AutoMain.seedChoosers("Test/Seed/Routine", "Test/Seed/Alliance", autos, "rotate180");
        assertEquals("Square test", topicValue("Test/Seed/Routine"));
        assertEquals("Blue", topicValue("Test/Seed/Alliance"));
    }

    @Test
    public void theAllianceChooserStartsOnTheMatchWideAllianceWhenOneIsKnown() {
        RobotConstants.Field.ALLIANCE = RobotConstants.Alliance.BLUE;
        Kinetic.setAlliance("red");
        AutoMain.seedChoosers("Test/Seed4/Routine", "Test/Seed4/Alliance", new String[]{"Square test"}, "mirrorX");
        assertEquals("Red", topicValue("Test/Seed4/Alliance"));
    }

    @Test
    public void theAutoChoosersAreLeftAloneWhenThereIsNothingToChoose() {
        RobotConstants.Auto.DEFAULT_AUTO = "Missing auto";
        AutoMain.seedChoosers("Test/Seed2/Routine", "Test/Seed2/Alliance", new String[]{"Square test"}, "none");
        assertEquals("an auto that is not on the robot", null, topicValue("Test/Seed2/Routine"));
        assertEquals("a project that does not flip has no alliance chooser", null, topicValue("Test/Seed2/Alliance"));
        RobotConstants.Auto.DEFAULT_AUTO = "";
        RobotConstants.Field.ALLIANCE = RobotConstants.Alliance.RED;
        AutoMain.seedChoosers("Test/Seed3/Routine", "Test/Seed3/Alliance", null, "mirrorX");
        assertEquals(null, topicValue("Test/Seed3/Routine"));
        assertEquals("Red", topicValue("Test/Seed3/Alliance"));
    }
}
