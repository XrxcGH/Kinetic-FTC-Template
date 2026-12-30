// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

/**
 * The claw servo's INIT report line: the pulse range from {@code getPwmRange()}, with the
 * configuration type inferred from it, printed only while {@code Claw.ENABLED} and only for a {@link PwmControl}.
 */
public class ClawReportTest {
    /** A servo port that reports one pulse range. */
    static final class FakePwm implements PwmControl {
        PwmRange range;

        FakePwm(double lowerUs, double upperUs) {
            range = new PwmRange(lowerUs, upperUs);
        }

        @Override
        public void setPwmRange(PwmRange r) {
            range = r;
        }

        @Override
        public PwmRange getPwmRange() {
            return range;
        }

        @Override
        public void setPwmEnable() {
        }

        @Override
        public void setPwmDisable() {
        }

        @Override
        public boolean isPwmEnabled() {
            return true;
        }

        @Override
        public void setPulseWidth(double usWidth) {
        }

        @Override
        public double getPulseWidth() {
            return 0;
        }
    }

    private boolean enabled;

    @Before
    public void setUp() {
        enabled = RobotConstants.Mechanisms.Claw.ENABLED;
        RobotConstants.Mechanisms.Claw.ENABLED = true;
    }

    @After
    public void tearDown() {
        RobotConstants.Mechanisms.Claw.ENABLED = enabled;
    }

    private static String name() {
        return "Claw servo \"" + RobotConstants.Hardware.CLAW + "\": ";
    }

    @Test
    public void theSdkDefaultRangeSaysHowToGetTheFullRange() {
        assertEquals(name() + "600-2400 us, the SDK default range. A full-range servo needs the \"Servo (full range)\" "
                        + "configuration type; re-measure OPEN_POSITION and CLOSED_POSITION after changing it.",
                Claw.pwmRangeReport(new FakePwm(PwmControl.PwmRange.usPulseLowerDefault,
                        PwmControl.PwmRange.usPulseUpperDefault)));
    }

    @Test
    public void theFullRangeTypeIsNamed() {
        assertEquals(name() + "500-2500 us, the full range (the \"Servo (full range)\" configuration type).",
                Claw.pwmRangeReport(new FakePwm(500, 2500)));
    }

    @Test
    public void anyOtherRangeIsPrintedAsItIs() {
        assertEquals(name() + "550-2450.5 us, set by its configuration type or by code.",
                Claw.pwmRangeReport(new FakePwm(550, 2450.5)));
    }

    @Test
    public void noLineWhileTheClawIsOffOrForAServoWithNoPwmControl() {
        assertNull("not a PwmControl", Claw.pwmRangeReport(new Object()));
        assertNull("no servo", Claw.pwmRangeReport(null));
        RobotConstants.Mechanisms.Claw.ENABLED = false;
        assertNull("Claw.ENABLED is false", Claw.pwmRangeReport(new FakePwm(600, 2400)));
    }
}
