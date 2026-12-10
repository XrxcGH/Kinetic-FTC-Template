package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticProject;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;
import com.kinetic.ftc.KineticAutoOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.Button;
import org.firstinspires.ftc.teamcode.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIO;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionIO;
import org.firstinspires.ftc.teamcode.util.GamepadEdges;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.HashSet;
import java.util.Set;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * The OpModes: their Driver Station names, the TeleOp's driver and operator bindings from RobotConstants.Controls, the
 * Auto's chooser defaults from RobotConstants.Auto, and the Vision check's pointer and tag list.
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
    private String defaultAuto;
    private RobotConstants.Alliance chooserAlliance;
    private boolean fieldCentric;

    @Before
    public void setUp() {
        KineticCommands.setClock(clock);
        defaultAuto = RobotConstants.Auto.DEFAULT_AUTO;
        chooserAlliance = RobotConstants.Auto.CHOOSER_ALLIANCE;
        fieldCentric = RobotConstants.Drive.FIELD_CENTRIC;
    }

    @After
    public void tearDown() {
        KineticCommands.setClock(null);
        RobotConstants.Auto.DEFAULT_AUTO = defaultAuto;
        RobotConstants.Auto.CHOOSER_ALLIANCE = chooserAlliance;
        RobotConstants.Drive.FIELD_CENTRIC = fieldCentric;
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
        assertTrue("runs Auto Builder autos", KineticAutoOpMode.class.isAssignableFrom(AutoMain.class));

        TeleOp check = VisionCheck.class.getAnnotation(TeleOp.class);
        assertNotNull(check);
        assertEquals("Vision check", check.name());
        assertEquals("Diagnostics", check.group());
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

    @Test
    public void theDriverSticksButtonsAndSlowMode() {
        RobotConstants.Drive.FIELD_CENTRIC = false;
        FakeDriveIO io = new FakeDriveIO();
        MecanumDrive drive = new MecanumDrive(io, null, KineticProject.defaults(), null);
        FakeButtons buttons = new FakeButtons();
        GamepadEdges driver = edges(buttons);
        tick(driver);

        // left stick pushed up (the SDK reads -1): every wheel forward
        TeleOpMain.drive(driver, drive, 0, -1, 0);
        double full = io.powers[0];
        assertTrue(full > 0);
        for (int i = 1; i < 4; i++) assertEquals(full, io.powers[i], EPS);

        buttons.down.add(RobotConstants.Controls.DRIVER_SLOW_MODE);
        tick(driver);
        TeleOpMain.drive(driver, drive, 0, -1, 0);
        assertEquals("slow mode scales the power", full * RobotConstants.Drive.SLOW_MODE_SCALE, io.powers[0], EPS);
        buttons.down.clear();

        // right stick pushed right (positive): turns clockwise, so the left wheels drive forward
        tick(driver);
        TeleOpMain.drive(driver, drive, 0, 0, 1);
        assertTrue(io.powers[DriveIO.FRONT_LEFT] > 0);
        assertTrue(io.powers[DriveIO.FRONT_RIGHT] < 0);

        assertFalse(drive.isFieldCentric());
        buttons.down.add(RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC);
        tick(driver);
        TeleOpMain.drive(driver, drive, 0, 0, 0);
        assertTrue("the toggle switches to field-centric", drive.isFieldCentric());
        tick(driver);
        TeleOpMain.drive(driver, drive, 0, 0, 0);
        assertTrue("held is one press", drive.isFieldCentric());
        buttons.down.clear();

        drive.setHeadingOffset(1.0);
        buttons.down.add(RobotConstants.Controls.DRIVER_RESET_HEADING);
        tick(driver);
        TeleOpMain.drive(driver, drive, 0, 0, 0);
        assertEquals("reset heading takes the current heading (0 with no localizer)", 0, drive.headingOffset(), EPS);
    }

    // ------------------------------------------------------------------------------------------------ Auto

    private static Object topicValue(String name) {
        Topic t = KineticCore.get().topics().get(name);
        return t == null ? null : t.value();
    }

    @Test
    public void theAutoChoosersStartOnRobotConstantsAuto() {
        RobotConstants.Auto.DEFAULT_AUTO = "Square test";
        RobotConstants.Auto.CHOOSER_ALLIANCE = RobotConstants.Alliance.BLUE;
        String[] autos = {"Drive forward and park", "Square test"};
        AutoMain.seedChoosers("Test/Seed/Routine", "Test/Seed/Alliance", autos, "rotate180");
        assertEquals("Square test", topicValue("Test/Seed/Routine"));
        assertEquals("Blue", topicValue("Test/Seed/Alliance"));
    }

    @Test
    public void theAutoChoosersAreLeftAloneWhenThereIsNothingToChoose() {
        RobotConstants.Auto.DEFAULT_AUTO = "Missing auto";
        AutoMain.seedChoosers("Test/Seed2/Routine", "Test/Seed2/Alliance", new String[]{"Square test"}, "none");
        assertEquals("an auto that is not on the robot", null, topicValue("Test/Seed2/Routine"));
        assertEquals("a project that does not flip has no alliance chooser", null, topicValue("Test/Seed2/Alliance"));
        RobotConstants.Auto.DEFAULT_AUTO = "";
        AutoMain.seedChoosers("Test/Seed3/Routine", "Test/Seed3/Alliance", null, "mirrorX");
        assertEquals(null, topicValue("Test/Seed3/Routine"));
        assertEquals("Red", topicValue("Test/Seed3/Alliance"));
    }
}
