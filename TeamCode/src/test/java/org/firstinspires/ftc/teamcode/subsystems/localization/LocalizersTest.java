package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.HardwareSelection;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/** Localizers: the type ids are Drive Tuning's, the default is one of them, and an unknown id is refused. */
public class LocalizersTest {
    @Test
    public void typeIdsAreDriveTuningIds() {
        // DriveLocalizerKind in Kinetic's protocol.ts, the ids RobotConstantsTest allows
        assertArrayEquals(new String[]{"pinpoint", "otos", "deadWheels3", "deadWheels2", "driveEncoders"},
                Localizers.TYPES);
        assertTrue(Arrays.asList(Localizers.TYPES).contains(RobotConstants.Localizer.TYPE));
    }

    /** Every localizer the setup check accepts can be built, so a passing setup never fails at the next step. */
    @Test
    public void theSetupCheckAndTheBuilderKnowTheSameIds() {
        List<String> checked = new ArrayList<String>();
        for (HardwareSelection.Odometry o : HardwareSelection.Odometry.values()) checked.add(o.id);
        assertEquals(Arrays.asList(Localizers.TYPES), checked);
    }

    @Test
    public void unknownTypeIsRefusedBeforeTouchingHardware() {
        for (String bad : new String[]{"Pinpoint", "driveencoders", "", null}) {
            try {
                Localizers.create(null, bad);
                fail("expected IllegalArgumentException for " + bad);
            } catch (IllegalArgumentException e) {
                assertTrue(e.getMessage(), e.getMessage()
                        .contains("pinpoint, otos, deadWheels3, deadWheels2, or driveEncoders"));
            }
        }
    }
}
