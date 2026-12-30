// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.LedSignals;

/**
 * The robot's indicator light: a PWM light on a servo port (for example the goBILDA RGB Indicator Light), named
 * {@code RobotConstants.Hardware.LED}, showing the {@link LedSignals} signal with the highest priority.
 *
 * <pre>
 *   Leds leds = Leds.create(hardwareMap);       // once, at INIT (Robot builds it)
 *   // every loop:
 *   leds.request(LedSignals.Signal.INTAKING);   // any number of requests
 *   leds.update(nowS);                          // shows the top request, then forgets the requests
 * </pre>
 *
 * <p>A PWM light picks its color from the servo position it is sent. {@link #position(LedSignals.Color)} holds the
 * positions the goBILDA RGB Indicator Light documents (each color's pulse width on the SDK's default 600 to 2400
 * microsecond servo range). For another PWM light, change that table. A REV Blinkin takes
 * {@link LedSignals.Color#blinkinPattern} instead, through the SDK's {@code RevBlinkinLedDriver}.
 *
 * <p>A light that is not in the active configuration turns the lights off with one plain log line, and every method
 * then does nothing, so the robot runs without one. The position is sent when it changes, and once a second, because
 * a hub that lost power for a moment may have forgotten it (each write costs bus time). No allocation per loop.
 */
public final class Leds {
    /** The name in the Kinetic app's log. */
    public static final String NAME = "Leds";

    /** The light's hardware: one PWM output, from 0 to 1. */
    public interface Light {
        /** Sends a servo position from 0 to 1. */
        void setPosition(double position);
    }

    private final Light light;
    private final String offStatus;
    private final LedSignals.Requests requests = new LedSignals.Requests();
    private LedSignals.Signal shown = LedSignals.Signal.OFF;
    /** A position that did not change is sent again after this long (seconds). */
    private static final double RESEND_S = 1;
    private double sent = Double.NaN;
    private double sentAtS;

    /**
     * The light named {@code RobotConstants.Hardware.LED}, found in {@code hardwareMap}. A missing light logs one line
     * and returns Leds that do nothing ({@link #enabled()} is false). Call it once, at INIT.
     */
    public static Leds create(final HardwareMap hardwareMap) {
        return create(new Finder() {
            @Override
            public Light find() {
                final Servo servo = hardwareMap.get(Servo.class, RobotConstants.Hardware.LED);
                return new Light() {
                    @Override
                    public void setPosition(double position) {
                        servo.setPosition(position);
                    }
                };
            }
        });
    }

    /** Finds the light; throws (as {@code hardwareMap.get} does) when it is not in the active configuration. */
    interface Finder {
        Light find();
    }

    /** As {@link #create(HardwareMap)}, with the light found by {@code finder} (unit tests pass one that throws). */
    static Leds create(Finder finder) {
        Light light;
        try {
            light = finder.find();
        } catch (RuntimeException e) {
            light = null;
        }
        if (light == null) {
            return off("The indicator light is off: no servo named \"" + RobotConstants.Hardware.LED
                    + "\" in the active configuration (RobotConstants.Hardware.LED). Add it, or ignore this line when "
                    + "the robot has no light.");
        }
        return new Leds(light);
    }

    /** Leds on any {@link Light} (a fake in unit tests). */
    public Leds(Light light) {
        if (light == null) throw new IllegalArgumentException("Leds needs a Light");
        this.light = light;
        this.offStatus = null;
    }

    private Leds(String offStatus) {
        this.light = null;
        this.offStatus = offStatus;
    }

    /** Leds that do nothing and log nothing (a robot built with no light). */
    public static Leds none() {
        return new Leds("No indicator light.");
    }

    /** Leds that do nothing, after one log line ({@code line}). */
    static Leds off(String line) {
        try {
            Kinetic.log("warn", NAME, line);
        } catch (RuntimeException ignored) {
            // the log line is a courtesy; the lights stay off either way
        }
        return new Leds(line);
    }

    /** Asks for {@code signal} until the next {@link #update(double)}; the highest priority request is shown. */
    public void request(LedSignals.Signal signal) {
        requests.request(signal);
    }

    /** Asks for {@code signal} when {@code when} is true. */
    public void requestIf(boolean when, LedSignals.Signal signal) {
        requests.requestIf(when, signal);
    }

    /**
     * Shows the highest priority signal requested since the last update (blinking on the clock {@code nowS}, in
     * seconds), then forgets every request. With nothing requested the light is off. Call it once per loop.
     */
    public void update(double nowS) {
        shown = requests.top();
        requests.clear();
        if (light == null) return;
        double position = position(shown.colorAt(nowS));
        if (position == sent && nowS - sentAtS < RESEND_S && nowS >= sentAtS) return;
        sent = position;
        sentAtS = nowS;
        light.setPosition(position);
    }

    /** False when no light was found; every other method then does nothing. */
    public boolean enabled() {
        return light != null;
    }

    /** "OK", or why the lights are off. */
    public String status() {
        return light == null ? offStatus : "OK";
    }

    /** The signal the last {@link #update(double)} chose (even when there is no light). */
    public LedSignals.Signal shown() {
        return shown;
    }

    /** The servo position last sent, or NaN before the first. */
    public double sentPosition() {
        return sent;
    }

    /**
     * The servo position that shows {@code color} on a goBILDA RGB Indicator Light (0 is off). Check the colors on your
     * light once; another PWM light needs its own table here.
     */
    public static double position(LedSignals.Color color) {
        if (color == null) return 0.0;
        switch (color) {
            case RED:
                return 0.277;
            case ORANGE:
                return 0.333;
            case YELLOW:
                return 0.388;
            case GREEN:
                return 0.500;
            case BLUE:
                return 0.611;
            case VIOLET:
                return 0.722;
            case WHITE:
                return 1.0;
            case OFF:
            default:
                return 0.0;
        }
    }
}
