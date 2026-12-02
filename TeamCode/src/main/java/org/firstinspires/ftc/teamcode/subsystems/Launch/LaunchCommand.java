package org.firstinspires.ftc.teamcode.subsystems.Launch;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;

import java.util.function.Consumer;

/**
 * One press = all 4 balls, every time the same. Used by Tele, Auto and the test OpModes.
 *
 *  1. WAIT: feed is HOLD (intake stopped, RPM + hood frozen by the OpMode) until the flywheel
 *           is steady at speed (Launcher.isReady()). If it already is, this takes 0 ms.
 *  2. GATE: open the gate, GATE_OPEN_MS for the servo.
 *  3. FEED: push all balls in one go for LAUNCH_MS. The transfer runs on its velocity PID, so the
 *           balls are always the same time apart. Each ball takes some flywheel speed, so later
 *           balls leave slower; hoodOffset adds a fixed hood change per ball to make up for it.
 *  4. End (also on cancel): gate closed, feed OFF.
 *
 * READY_TIMEOUT_MS is only a safety so it can never hang; normally it never triggers.
 * Pressing again while it runs does nothing.
 */
@Config
public final class LaunchCommand {
    public static long READY_TIMEOUT_MS = 2000;
    public static long GATE_OPEN_MS = 70;
    public static long LAUNCH_MS = 800;

    // ---- Fixed hood offset per ball (added to the frozen hood while feeding) ----
    /** Time between two balls going out. Measure it: LAUNCH_MS-ish / 4 with the PID feed. */
    public static long BALL_SPACING_MS = 40;
    /** Move the hood this much before the ball gets there (servo travel time). */
    public static long HOOD_LEAD_MS = 0;
    /** Hood offset for balls 1..4. Ball 1 leaves at full RPM so normally 0. Tune the sign on the robot. */
    public static double HOOD_OFFSET_1 = 0;
    public static double HOOD_OFFSET_2 = 0.005;
    public static double HOOD_OFFSET_3 = 0.01;
    public static double HOOD_OFFSET_4 = 0.01;

    /** Read by the OpMode every loop: hood = frozen hood + hoodOffset. 0 when not feeding. */
    public static double hoodOffset = 0;
    /** Which ball (1..4) the hood is set for right now, 0 when not feeding. */
    public static int hoodBall = 0;

    /** Telemetry about the last shot. */
    public static long lastWaitMs = 0;
    public static boolean lastWasReady = false;
    public static double lastDropRpm = 0;

    /** What the OpMode does with the intake/transfer and the shot. */
    public enum Feed {
        /** Not shooting: intake as the driver / auto wants, RPM + hood follow the table. */
        OFF,
        /** Waiting for the flywheel: intake stopped, RPM + hood frozen. */
        HOLD,
        /** Balls going out: intake in shoot mode, RPM + hood frozen. */
        FEED
    }

    private enum Phase { WAIT, GATE, FEED, DONE }

    private LaunchCommand() {}

    public static Command create(Launcher launcher, Gate gate, Consumer<Feed> setFeed) {
        final Phase[] phase = {Phase.DONE};
        final long[] phaseStart = {0};
        final double[] minRpm = {0};

        return Command.build()
                .setStart(() -> {
                    phase[0] = Phase.WAIT;
                    phaseStart[0] = System.nanoTime();
                    hoodOffset = 0;
                    hoodBall = 0;
                    gate.setMode(Gate.Mode.CLOSE);
                    setFeed.accept(Feed.HOLD);
                })
                .setExecute(() -> {
                    long now = System.nanoTime();
                    long ms = (now - phaseStart[0]) / 1_000_000L;
                    switch (phase[0]) {
                        case WAIT:
                            boolean ready = launcher.isReady();
                            if (ready || ms >= READY_TIMEOUT_MS) {
                                lastWaitMs = ms;
                                lastWasReady = ready;
                                gate.setMode(Gate.Mode.OPEN);
                                phase[0] = Phase.GATE;
                                phaseStart[0] = now;
                            }
                            break;
                        case GATE:
                            if (ms >= GATE_OPEN_MS) {
                                setFeed.accept(Feed.FEED);
                                minRpm[0] = launcher.getRPM();
                                phase[0] = Phase.FEED;
                                phaseStart[0] = now;
                            }
                            break;
                        case FEED:
                            minRpm[0] = Math.min(minRpm[0], launcher.getRPM());
                            lastDropRpm = launcher.getTargetRPM() - minRpm[0];
                            int ball = (int) Math.min(3, (ms + HOOD_LEAD_MS) / Math.max(1, BALL_SPACING_MS));
                            hoodBall = ball + 1;
                            hoodOffset = ball == 0 ? HOOD_OFFSET_1 : ball == 1 ? HOOD_OFFSET_2
                                                                     : ball == 2 ? HOOD_OFFSET_3 : HOOD_OFFSET_4;
                            if (ms >= LAUNCH_MS) phase[0] = Phase.DONE;
                            break;
                        default:
                            break;
                    }
                })
                .setDone(() -> phase[0] == Phase.DONE)
                .setEnd(reason -> {
                    phase[0] = Phase.DONE;
                    hoodOffset = 0;
                    hoodBall = 0;
                    gate.setMode(Gate.Mode.CLOSE);
                    setFeed.accept(Feed.OFF);
                })
                .requiring(gate)
                .setPriority(10)
                .setConflictBehavior(ConflictBehavior.CANCEL);
    }
}
