package org.firstinspires.ftc.teamcode.subsystems.Launch;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

/**
 * One press = shoot every ball. Used by Tele, Auto and the test OpModes.
 *
 * ONE_BY_ONE = false (default): VOLLEY. FEED without stopping for VOLLEY_MS, after the same
 * WAIT (flywheel + aim ready) and GATE steps. The transfer runs on its velocity PID, so the
 * balls are always the same distance apart and every volley loses speed the same way.
 * On the robot only this mode gets all 4 balls out: after a stop, balls 3 and 4 do not start
 * moving again (tested with intake / transfer pushing during the pause, and with both tavalug
 * positions).
 *
 * ONE_BY_ONE = true: every ball leaves at the same flywheel speed.
 *  1. WAIT:    feed HOLD (intake + transfer stopped, RPM + hood frozen by the OpMode) until the
 *              flywheel is ready AND the aim is ready (turret on target, robot still).
 *  2. GATE:    open the gate, wait GATE_OPEN_MS for the servo to get there.
 *  3. FEED:    transfer pushes (velocity PID) until the flywheel speed drops by SHOT_DROP_RPM
 *              = a ball went through.
 *  4. RECOVER: feed HOLD again until the flywheel is back at speed (and aim ready),
 *              then FEED for the next ball.
 *     After MAX_BALLS balls, or when FEED runs BALL_TIMEOUT_MS without a ball (empty): TAIL.
 *  5. TAIL:    wait TAIL_MS so the last ball is fully out, then end.
 *  End (also on cancel): gate closed, feed OFF.
 *
 * Timeouts only stop it from hanging. If one triggers, the telemetry shows it
 * (lastWasReady / lastAimOk / lastEnd) - it means something needs tuning.
 */
@Config
public final class LaunchCommand {
    public static boolean ONE_BY_ONE = false;
    public static int MAX_BALLS = 4;
    public static long READY_TIMEOUT_MS = 2500;
    /**
     * PACK: while waiting for the flywheel, push the balls gently against the CLOSED gate for at
     * least this long, so every volley starts with the balls sitting the same way (tight).
     * 0 = off (default): nothing runs before the gate is open; then transfer + intake start.
     */
    public static long PACK_MS = 0;
    // 120 and 200 shot the same on the robot; 150 keeps a little margin for the servo.
    public static long GATE_OPEN_MS = 150;
    /** Flywheel this far below target (hub RPM) = a ball is going through. */
    public static double SHOT_DROP_RPM = 60;
    /** Feeding this long without a ball = no more balls. */
    public static long BALL_TIMEOUT_MS = 700;
    /** Most time to wait for the flywheel to recover between balls. */
    public static long RECOVER_TIMEOUT_MS = 1500;
    /** After the last ball, before closing the gate. */
    public static long TAIL_MS = 120;
    /** Volley mode only: feed time. */
    // At 200 ms the last ball stayed in; 300 ms got all 4 out. +150 ms margin.
    public static long VOLLEY_MS = 450;

    // ---- Telemetry about the last shot ----
    public static long lastWaitMs = 0;
    public static boolean lastWasReady = false;
    public static boolean lastAimOk = false;
    public static int lastBalls = 0;
    public static double lastDropRpm = 0;
    /** Flywheel speed (avg) each ball saw when its feed started, minus target. */
    public static String lastBallErr = "";
    /** Recovery wait before each ball after the first, ms. */
    public static String lastRecoverMs = "";
    public static String lastEnd = "";
    /** Lowest battery voltage during the last shot (under load). */
    public static double lastMinVolts = Double.NaN;

    /** What the OpMode does with the intake/transfer. */
    public enum Feed {
        /** Not shooting: intake as the driver / auto wants, RPM + hood follow the table. */
        OFF,
        /** Waiting (flywheel / aim): intake + transfer stopped, RPM + hood frozen. */
        HOLD,
        /** Waiting with the gate closed, balls pushed gently against it (IntakeSystem.PACK_*). */
        PACK,
        /** Pushing a ball: intake + transfer in shoot mode, RPM + hood frozen. */
        FEED,
        /** Between two balls: transfer stopped, intake as IntakeSystem.PAUSE_*, RPM + hood frozen. */
        PAUSE
    }

    /**
     * IntakeSystem state for a feed value. OFF -> whatever the driver / auto routine wants.
     * 2 = shoot, 5 = pause between balls, 0 = stopped.
     */
    public static double intakeState(Feed feed, double whenOff) {
        switch (feed) {
            case FEED: return 2;
            case PAUSE: return 5;
            case PACK: return 6;
            case HOLD: return 0;
            default: return whenOff;
        }
    }

    private enum Phase { WAIT, GATE, FEED, RECOVER, TAIL, DONE }

    private LaunchCommand() {}

    /** No aim check (test OpModes without a turret target). */
    public static Command create(Launcher launcher, Gate gate, Consumer<Feed> setFeed) {
        return create(launcher, gate, setFeed, () -> true);
    }

    /**
     * @param aimReady true when the shot is aimed (turret settled on target, robot not moving).
     */
    public static Command create(Launcher launcher, Gate gate, Consumer<Feed> setFeed,
                                 BooleanSupplier aimReady) {
        final Phase[] phase = {Phase.DONE};
        final long[] phaseStart = {0};
        final long[] ballTime = {0};
        final int[] balls = {0};
        final boolean[] armed = {true};
        final double[] minRpm = {0};
        final StringBuilder ballErr = new StringBuilder();
        final StringBuilder recover = new StringBuilder();

        return Command.build()
                .setStart(() -> {
                    phase[0] = Phase.WAIT;
                    phaseStart[0] = System.nanoTime();
                    balls[0] = 0;
                    armed[0] = true;
                    minRpm[0] = Double.MAX_VALUE;
                    ballErr.setLength(0);
                    recover.setLength(0);
                    lastBalls = 0;
                    lastDropRpm = 0;
                    lastBallErr = "";
                    lastRecoverMs = "";
                    lastEnd = "running";
                    launcher.resetMinVoltage();
                    gate.setMode(Gate.Mode.CLOSE);
                    setFeed.accept(PACK_MS > 0 ? Feed.PACK : Feed.HOLD);
                })
                .setExecute(() -> {
                    long now = System.nanoTime();
                    long ms = (now - phaseStart[0]) / 1_000_000L;
                    double target = launcher.getTargetRPM();
                    double rpm = launcher.getRPM();

                    // Ball detection: a sudden drop below target - SHOT_DROP_RPM.
                    boolean newBall = false;
                    if (phase[0] == Phase.FEED || phase[0] == Phase.RECOVER || phase[0] == Phase.TAIL) {
                        minRpm[0] = Math.min(minRpm[0], rpm);
                        lastDropRpm = target - minRpm[0];
                        if (armed[0] && rpm < target - SHOT_DROP_RPM) {
                            armed[0] = false;
                            newBall = true;
                            balls[0]++;
                            lastBalls = balls[0];
                            ballTime[0] = now;
                        } else if (!armed[0] && rpm > target - SHOT_DROP_RPM / 2) {
                            armed[0] = true;
                        }
                    }

                    switch (phase[0]) {
                        case WAIT: {
                            boolean ready = launcher.isReady();
                            boolean aim = aimReady.getAsBoolean();
                            if ((ready && aim && ms >= PACK_MS) || ms >= READY_TIMEOUT_MS) {
                                lastWaitMs = ms;
                                lastWasReady = ready;
                                lastAimOk = aim;
                                setFeed.accept(Feed.HOLD); // stop pushing while the gate opens
                                gate.setMode(Gate.Mode.OPEN);
                                go(phase, phaseStart, Phase.GATE, now);
                            }
                            break;
                        }
                        case GATE:
                            if (ms >= GATE_OPEN_MS) startFeed(launcher, setFeed, ballErr, phase, phaseStart, now);
                            break;
                        case FEED:
                            if (!ONE_BY_ONE) {
                                // Volley: log roughly what speed each later ball met (the average
                                // is still mostly from before this ball's dip).
                                if (newBall && balls[0] > 1) {
                                    ballErr.append(String.format(" %+.0f",
                                            launcher.getSmoothRPM() - launcher.getTargetRPM()));
                                    lastBallErr = ballErr.toString();
                                }
                                if (ms >= VOLLEY_MS) finish(setFeed, phase, phaseStart, now, "volley done");
                            } else if (newBall) {
                                if (balls[0] >= MAX_BALLS) {
                                    finish(setFeed, phase, phaseStart, now, "all " + MAX_BALLS + " balls");
                                } else {
                                    setFeed.accept(Feed.PAUSE);
                                    go(phase, phaseStart, Phase.RECOVER, now);
                                }
                            } else if (ms >= BALL_TIMEOUT_MS) {
                                finish(setFeed, phase, phaseStart, now, "empty after " + balls[0]);
                            }
                            break;
                        case RECOVER:
                            if (newBall && balls[0] >= MAX_BALLS) {
                                finish(setFeed, phase, phaseStart, now, "all " + MAX_BALLS + " balls");
                                break;
                            }
                            boolean back = launcher.isReadySince(ballTime[0]) && aimReady.getAsBoolean();
                            boolean timeout = ms >= RECOVER_TIMEOUT_MS;
                            if (back || timeout) {
                                if (recover.length() > 0) recover.append(' ');
                                recover.append(ms).append(timeout ? "!" : "");
                                lastRecoverMs = recover.toString();
                                startFeed(launcher, setFeed, ballErr, phase, phaseStart, now);
                            }
                            break;
                        case TAIL:
                            if (ms >= TAIL_MS) phase[0] = Phase.DONE;
                            break;
                        default:
                            break;
                    }
                })
                .setDone(() -> phase[0] == Phase.DONE)
                .setEnd(reason -> {
                    lastMinVolts = launcher.getMinVoltage();
                    if (phase[0] != Phase.DONE && phase[0] != Phase.TAIL) lastEnd = "cancelled";
                    phase[0] = Phase.DONE;
                    gate.setMode(Gate.Mode.CLOSE);
                    setFeed.accept(Feed.OFF);
                })
                .requiring(gate)
                .setPriority(10)
                .setConflictBehavior(ConflictBehavior.CANCEL);
    }

    private static void go(Phase[] phase, long[] phaseStart, Phase p, long now) {
        phase[0] = p;
        phaseStart[0] = now;
    }

    private static void startFeed(Launcher launcher, Consumer<Feed> setFeed, StringBuilder ballErr,
                                  Phase[] phase, long[] phaseStart, long now) {
        if (ballErr.length() > 0) ballErr.append(' ');
        ballErr.append(String.format("%+.0f", launcher.getSmoothRPM() - launcher.getTargetRPM()));
        lastBallErr = ballErr.toString();
        setFeed.accept(Feed.FEED);
        go(phase, phaseStart, Phase.FEED, now);
    }

    private static void finish(Consumer<Feed> setFeed, Phase[] phase, long[] phaseStart, long now, String why) {
        lastEnd = why;
        setFeed.accept(Feed.HOLD);
        go(phase, phaseStart, Phase.TAIL, now);
    }
}
