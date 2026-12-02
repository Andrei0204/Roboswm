package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.subsystems.Launch.Pivot;

import java.util.Map;
import java.util.TreeMap;

/**
 * Distance -> (flywheel RPM, hood position) lookup with linear interpolation.
 *
 * Distances outside the table are clamped to the nearest end point (no extrapolation),
 * so a bad pose never commands a crazy RPM.
 *
 * Usage:
 *   ShotTable.Shot s = ShotTable.get(distanceInches);
 *   launcher.setTargetRPM(s.rpm);
 *   pivot.setPos(s.hood);
 */
public final class ShotTable {
    private ShotTable() {
    }

    public static final class Shot {
        public final double rpm;
        public final double hood;

        public Shot(double rpm, double hood) {
            this.rpm = rpm;
            this.hood = hood;
        }

        @Override
        public String toString() {
            return "Shot{rpm=" + rpm + ", hood=" + hood + "}";
        }
    }

    private static final TreeMap<Double, Shot> TABLE = new TreeMap<>();

    static {


        // Old points (tuned before the new launcher). Temporary until the new ones are saved
        // from Tele (gamepad 2 X). Hood 0.42 is clamped to Pivot.MIN = 0.43.
//        add(50.6, 2370, 0.42);
//        add(46, 2370, 0.42);
        add(40, 2340, 0.434);
//        add(35, 2340, 0.474);
//        add(41.9, 2320, 0.435); // single-point setup; 2320 sits oddly between 2340 and 2370

//        add(34, 2450, 0.49);
    }
//
//        add(56.5, 2440 , 0.46);
//        add(50.3, 2390 , 0.468);
//        add(45, 2350 , 0.478);
//        add(40, 2350 , 0.486);


    /** Adds or replaces a data point. Call from anywhere to tune the table. */
    public static void add(double distance, double rpm, double hood) {
        TABLE.put(distance, new Shot(rpm, hood));
    }

    /** Interpolated shot for a distance (same units as the table, inches). */
    public static Shot get(double distance) {
        Shot s = getRaw(distance);
        // The hood cannot go past Pivot's limits, so report what it will really do.
        double hood = Math.max(Pivot.MIN, Math.min(Pivot.MAX, s.hood));
        return hood == s.hood ? s : new Shot(s.rpm, hood);
    }

    private static Shot getRaw(double distance) {
        if (TABLE.isEmpty()) throw new IllegalStateException("ShotTable is empty");
        if (Double.isNaN(distance)) return TABLE.firstEntry().getValue();

        Map.Entry<Double, Shot> lo = TABLE.floorEntry(distance);
        Map.Entry<Double, Shot> hi = TABLE.ceilingEntry(distance);

        if (lo == null) return hi.getValue();   // closer than the first point
        if (hi == null) return lo.getValue();   // farther than the last point
        if (lo.getKey().equals(hi.getKey())) return lo.getValue();

        double t = (distance - lo.getKey()) / (hi.getKey() - lo.getKey());
        return new Shot(
                lo.getValue().rpm + t * (hi.getValue().rpm - lo.getValue().rpm),
                lo.getValue().hood + t * (hi.getValue().hood - lo.getValue().hood));
    }

    public static double minDistance() {
        return TABLE.firstKey();
    }

    public static double maxDistance() {
        return TABLE.lastKey();
    }

    public static double getRpm(double distance) {
        return get(distance).rpm;
    }

    public static double getHood(double distance) {
        return get(distance).hood;
    }
}
