// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.auto.KineticProject;
import com.qualcomm.hardware.motors.GoBILDA5202Series;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.junit.Assume;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Test helper for the hardware package: the shipped project, inputs read from today's constants, a plain set of
 * inputs that does not depend on them, configured motor types taken from the SDK's own annotations, and the default
 * drive configuration.
 */
final class HardwareFixtures {
    /** A motor configured as "GoBILDA 5202/3/4 series", as goBILDA Yellow Jacket motors are. */
    static final Inventory.MotorType GOBILDA = Inventory.MotorType.ofSdkClass(GoBILDA5202Series.class);

    private HardwareFixtures() {
    }

    /** The template's own kinetic.project.json, parsed by the library. */
    static KineticProject shippedProject() {
        return KineticProject.parse(TemplateAssets.read(TemplateAssets.asset("kinetic.project.json")));
    }

    /** Inputs from today's RobotConstants and the shipped project. */
    static HardwareSelection.Inputs shipped() {
        return HardwareSelection.Inputs.fromConstants(shippedProject());
    }

    /**
     * Inputs that do not depend on RobotConstants: mecanum, not holonomic-checked, the template's example selectors,
     * a 4.094 in wheel, every ticks field at 0 (derive), and a drive kV that is set (so no kV line).
     */
    static HardwareSelection.Inputs plain() {
        HardwareSelection.Inputs in = new HardwareSelection.Inputs();
        in.wheelDiameterIn = 4.094;
        in.projectDriveKv = 0.01;
        return in;
    }

    /** The four drive motors under the default names, configured as this type. */
    static Inventory.Builder driveMotors(Inventory.MotorType type) {
        return Inventory.builder().motors(type, RobotConstants.Hardware.FRONT_LEFT,
                RobotConstants.Hardware.FRONT_RIGHT, RobotConstants.Hardware.BACK_LEFT,
                RobotConstants.Hardware.BACK_RIGHT);
    }

    /** Skips a test about dead wheels on ports of their own when this robot plugs one into a drive motor's port. */
    static void assumeDeadWheelsHaveTheirOwnPorts() {
        List<String> drive = Arrays.asList(RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Hardware.FRONT_RIGHT,
                RobotConstants.Hardware.BACK_LEFT, RobotConstants.Hardware.BACK_RIGHT);
        for (String pod : Arrays.asList(RobotConstants.Hardware.PAR_LEFT, RobotConstants.Hardware.PAR_RIGHT,
                RobotConstants.Hardware.PERP)) {
            Assume.assumeFalse(pod + " is a drive motor's port", drive.contains(pod));
        }
    }

    /** Validates these inputs on this configuration. */
    static List<HardwareValidation.Problem> check(HardwareSelection.Inputs in, Inventory inv) {
        return HardwareValidation.check(HardwareSelection.resolve(in, inv), inv);
    }

    /** The messages of the problems at one level, in order. */
    static List<String> messages(List<HardwareValidation.Problem> problems, HardwareValidation.Level level) {
        List<String> out = new ArrayList<String>();
        for (HardwareValidation.Problem p : HardwareValidation.at(problems, level)) out.add(p.message);
        return out;
    }

    /** Relative closeness: |actual - expected| within rel x |expected|. */
    static boolean near(double expected, double actual, double rel) {
        return Math.abs(actual - expected) <= rel * Math.abs(expected);
    }
}
