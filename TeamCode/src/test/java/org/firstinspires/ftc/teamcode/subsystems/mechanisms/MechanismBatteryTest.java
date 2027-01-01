// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.junit.Test;

import static org.junit.Assert.assertEquals;

/** The battery volts that the mechanisms work with. */
public class MechanismBatteryTest {
    /** The hub with the least volts is the one whose motors need the most power. */
    @Test
    public void theLowestHubCounts() {
        FakeHardwareMap hardware = new FakeHardwareMap();
        hardware.battery(11);
        hardware.battery("Expansion Hub", 12.5);
        assertEquals(11, new MechanismBattery(hardware.map).volts(), 1e-9);
    }
}
