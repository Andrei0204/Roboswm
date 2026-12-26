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

    /** Front (audience) goal table. */
    private static final TreeMap<Double, Shot> TABLE = new TreeMap<>();
    /** Rear goal table. */
    private static final TreeMap<Double, Shot> REAR_TABLE = new TreeMap<>();

    static {
        // ---------------- FRONT (audience) ----------------
        add(41.4, 2250, 0.24);
        add(47.2, 2250, 0.28    );
        add(51.5, 2350, 0.28);
        add(57.1, 2340, 0.33);
//        add(34, 2450, 0.49);

        // ---------------- REAR ----------------
        // PLACEHOLDERS copied from front: replace with measured rear shots
        // (ShooterTuneTele, press B for REAR, copy the TABLE LINE as addRear(...)).
        addRear(41.4 -1, 2250, 0.24);
        addRear(47.2 -1, 2250, 0.28);
        addRear(51.5 -1, 2350, 0.28);
        addRear(57.1 -1, 2340, 0.33);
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

    /** Adds or replaces a data point in the REAR table. */
    public static void addRear(double distance, double rpm, double hood) {
        REAR_TABLE.put(distance, new Shot(rpm, hood));
    }

    /** Interpolated shot from the FRONT table (inches). */
    public static Shot get(double distance) {
        return get(false, distance);
    }

    /** Interpolated shot from the REAR table (rear=true) or FRONT table (rear=false). */
    public static Shot get(boolean rear, double distance) {
        Shot s = getRaw(rear ? REAR_TABLE : TABLE, distance);
        // The hood cannot go past Pivot's limits, so report what it will really do.
        double hood = Math.max(Pivot.MIN, Math.min(Pivot.MAX, s.hood));
        return hood == s.hood ? s : new Shot(s.rpm, hood);
    }

    private static Shot getRaw(TreeMap<Double, Shot> table, double distance) {
        if (table.isEmpty()) throw new IllegalStateException("ShotTable is empty");
        if (Double.isNaN(distance)) return table.firstEntry().getValue();

        Map.Entry<Double, Shot> lo = table.floorEntry(distance);
        Map.Entry<Double, Shot> hi = table.ceilingEntry(distance);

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

    public static double minDistance(boolean rear) {
        return (rear ? REAR_TABLE : TABLE).firstKey();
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
