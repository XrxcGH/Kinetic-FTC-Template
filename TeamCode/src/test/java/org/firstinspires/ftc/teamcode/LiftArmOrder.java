// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;

/**
 * An example order for a lift and an arm that can hit each other: the arm swings out only while the lift is up, and the
 * lift moves down only while the arm is in. At START and at rehome, the arm homes first. docs/TUNING.md says how to use it.
 * It also orders your own commands that use the setpoints: the arm's SCORE waits until the lift was sent to its SCORE.
 */
final class LiftArmOrder {
    private final double armInDeg;
    private final double liftUpIn;
    /** The arm knows its angle, and it is in. */
    private boolean armIn;
    /** The lift knows its height, holds it for SCORE, and is up. */
    private boolean liftUp;

    /**
     * Below armInDeg, the arm does not touch anything while the lift moves: more than the arm's STOW and INTAKE angles.
     * Above liftUpIn, the arm can swing out: less than the lift's SCORE height.
     */
    LiftArmOrder(double armInDeg, double liftUpIn) {
        this.armInDeg = armInDeg;
        this.liftUpIn = liftUpIn;
    }

    /** Without an arm there is nothing to wait for. When an enabled arm is missing, the lift does not home. */
    Lift lift(Lift.LiftIO io) {
        return RobotConstants.Mechanisms.Arm.ENABLED ? new OrderedLift(io) : new Lift(io);
    }

    Arm arm(Arm.ArmIO io) {
        return RobotConstants.Mechanisms.Lift.ENABLED ? new OrderedArm(io) : new Arm(io);
    }

    private final class OrderedLift extends Lift {
        private Setpoint wanted;
        private boolean homing;
        private boolean homeLater;

        OrderedLift(LiftIO io) {
            super(io);
        }

        @Override
        public void goTo(Setpoint s) {
            wanted = s;
            if (armIn || s == Setpoint.SCORE) super.goTo(s); // else update() sends it once the arm is in
        }

        @Override
        public void goTo(double inches) {
            wanted = null; // a height of your own has no order
            super.goTo(inches);
        }

        @Override
        public void stop() {
            wanted = null;
            super.stop();
        }


        /** Holds its height until the arm is in, and homes then. */
        @Override
        public void rehome() {
            homing = false;
            super.holdStill();
            homeLater = true;
        }

        @Override
        public void update() {
            liftUp = false; // also when the lift's code fails below
            if (armIn && homeLater) {
                homeLater = false;
                super.stop(); // forgets the height it held
                super.rehome();
            }
            if (armIn && wanted != null && setpoint() != wanted) super.goTo(wanted);
            boolean homed = isHomed();
            if (homed) homing = false;
            else if (armIn) homing = true;
            if (homed || homing) super.update();
            else super.stop(); // it waits for the arm. Never just skip update(): the motor would keep its last power
            liftUp = homed && isHomed() && setpoint() == Setpoint.SCORE && position() > liftUpIn
                    && control().velocity() > -5; // not on its way down
        }

        /** Not while it still waits for the arm. */
        @Override
        public boolean atTarget() {
            return (wanted == null || setpoint() == wanted) && super.atTarget();
        }
    }

    private final class OrderedArm extends Arm {
        private Setpoint wanted;

        OrderedArm(ArmIO io) {
            super(io);
        }

        @Override
        public void goTo(Setpoint s) {
            wanted = s;
            super.goTo(allowed());
        }

        @Override
        public void goTo(double degrees) {
            wanted = null; // an angle of your own has no order
            super.goTo(degrees);
        }

        @Override
        public void stop() {
            wanted = null;
            super.stop();
        }

        @Override
        public void rehome() {
            armIn = false;
            super.rehome();
        }

        @Override
        public void update() {
            armIn = false; // also when the arm's code fails below
            if (wanted != null && setpoint() != allowed()) super.goTo(allowed());
            super.update();
            boolean known = isHomed() && !Double.isNaN(inputs().positionTicks);
            armIn = known && position() < armInDeg && control().velocity() < 10; // not on its way out
        }

        /** SCORE waits at STOW until the lift is up, and the arm comes back in when the lift fails. */
        private Setpoint allowed() {
            return wanted == Setpoint.SCORE && !liftUp ? Setpoint.STOW : wanted;
        }

        /** Not while it still waits for the lift, or SCORE would let go of the piece with the arm down. */
        @Override
        public boolean atTarget() {
            return (wanted == null || setpoint() == wanted) && super.atTarget();
        }
    }
}
