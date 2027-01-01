// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;

/**
 * A clock the tests move by hand. {@link #install()} makes it Kinetic's auto clock ({@code KineticCommands.nowS()}),
 * which the mechanisms and Kinetic's controller read; {@link #uninstall()} restores the system clock.
 */
final class TestClock implements KineticClock {
    private double now = 100.0;

    @Override
    public double nowS() {
        return now;
    }

    /** Moves time forward by {@code seconds}. */
    void advance(double seconds) {
        now += seconds;
    }

    /** Makes this the auto clock and returns it. */
    TestClock install() {
        KineticCommands.setClock(this);
        return this;
    }

    /** Restores the system clock. */
    static void uninstall() {
        KineticCommands.setClock(null);
    }
}
