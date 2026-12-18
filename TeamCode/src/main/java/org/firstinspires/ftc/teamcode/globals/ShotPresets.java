package org.firstinspires.ftc.teamcode.globals;

import com.bylazar.configurables.annotations.Configurable;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

// Shot presets. You tune THREE of them by hand in the Shooter Tuner, the code works out the other slots.
// All three are tuned in the field frame of ZeroPoint, for the alliance whose corner you zero in (ZeroPoint.tunedBlue).
//   CORNER    one spot in the corner where you zero.
//   FLOWER A  one spot at the flower on that corner's side.
//   FLOWER B  tuned at the SAME flower, but it is the preset used at the OPPOSITE flower: its spot is mirrored in both
//             axes (turned 180 degrees about the field centre), its turret and hood angles are kept.
// A preset = where to park (x, y, heading) + the turret servo angle + the hood servo angle. The flywheel always runs at
// Shooter.targetTicks.
//
// Each alliance gets 4 slots. The other alliance is the mirror image of the tuned one (see Field), so you tune nothing twice.
//   1 corner (tuned corner)
//   2 corner, partner (the tuned corner mirrored in one axis, Field.partnerFlipsX)
//   3 flower A (at the flower on the tuned corner's side)
//   4 flower B (at the opposite flower: mirrored in both axes)
// A mirror image swaps the turret's left and right, so the turret servo angle is mirrored about Turret.straightServoDeg.
// The hood angle never changes. Hide a slot you do not want with blueUseN / redUseN = false.
@Configurable
public class ShotPresets {

    public static final int COUNT = 4;

    // ===== THE 3 PRESETS YOU TUNE (the Shooter Tuner prints the line to paste over each one) =====
    public static double cornerX = 0, cornerY = 0, cornerHeading = 0, cornerTurret = 177.5, cornerHood = 160;
    public static boolean cornerSet = false;
    public static double flowerAX = 0, flowerAY = 0, flowerAHeading = 0, flowerATurret = 177.5, flowerAHood = 160;
    public static boolean flowerASet = false;
    public static double flowerBX = 0, flowerBY = 0, flowerBHeading = 0, flowerBTurret = 177.5, flowerBHood = 160;
    public static boolean flowerBSet = false;

    // false: you tuned flower B at the same flower as A (its spot is reflected to the opposite flower).
    // true:  you tuned flower B standing at the opposite flower itself, so its spot is used as it is.
    public static boolean flowerBTunedAtOppositeFlower = false;

    // ===== WHICH SLOTS EXIST FOR EACH ALLIANCE =====

    public static boolean blueUse1 = true, blueUse2 = true, blueUse3 = true, blueUse4 = true;
    public static boolean redUse1 = true, redUse2 = true, redUse3 = true, redUse4 = true;

    // ===== FIXES FOR A SLOT (from the CHECK part of the Shooter Tuner), servo degrees added to the worked out preset =====
    // Normally all 0. Use them if a mirrored preset does not work exactly in some slot.

    public static double blueAdj1Turret = 0, blueAdj1Hood = 0;
    public static double blueAdj2Turret = 0, blueAdj2Hood = 0;
    public static double blueAdj3Turret = 0, blueAdj3Hood = 0;
    public static double blueAdj4Turret = 0, blueAdj4Hood = 0;
    public static double redAdj1Turret = 0, redAdj1Hood = 0;
    public static double redAdj2Turret = 0, redAdj2Hood = 0;
    public static double redAdj3Turret = 0, redAdj3Hood = 0;
    public static double redAdj4Turret = 0, redAdj4Hood = 0;

    // ---------- what a slot is ----------

    public static boolean isCorner(int n) {
        return n == 1 || n == 2;
    }

    public static String slotName(int n) {
        switch (n) {
            case 1: return "corner (tuned corner)";
            case 2: return "corner (partner, mirrored)";
            case 3: return "flower A (tuned side)";
            case 4: return "flower B (opposite flower)";
        }
        return "?";
    }

    private static boolean other(boolean blue) {
        return blue != ZeroPoint.tunedBlue;
    }

    /** The slot is a mirror image of the tuned preset in x (after the alliance flip is included). */
    public static boolean flipsX(boolean blue, int n) {
        boolean point = n == 4 && !flowerBTunedAtOppositeFlower;
        return Field.flipX(n == 2, point, other(blue));
    }

    public static boolean flipsY(boolean blue, int n) {
        boolean point = n == 4 && !flowerBTunedAtOppositeFlower;
        return Field.flipY(n == 2, point, other(blue));
    }

    /** One flip only = a mirror image, so the turret swaps sides. Two flips = a turn, the turret keeps its angle. */
    public static boolean mirrorsTurret(boolean blue, int n) {
        return flipsX(blue, n) ^ flipsY(blue, n);
    }

    // the tuned preset that slot n comes from
    private static double baseX(int n) {
        return n <= 2 ? cornerX : n == 3 ? flowerAX : flowerBX;
    }

    private static double baseY(int n) {
        return n <= 2 ? cornerY : n == 3 ? flowerAY : flowerBY;
    }

    private static double baseHeading(int n) {
        return n <= 2 ? cornerHeading : n == 3 ? flowerAHeading : flowerBHeading;
    }

    private static double tunedTurret(int n) {
        return n <= 2 ? cornerTurret : n == 3 ? flowerATurret : flowerBTurret;
    }

    private static double tunedHood(int n) {
        return n <= 2 ? cornerHood : n == 3 ? flowerAHood : flowerBHood;
    }

    /** Turret servo angle of slot n before any fix: the tuned angle, mirrored about straight when the slot is a mirror image. */
    public static double turretBase(boolean blue, int n) {
        double t = tunedTurret(n);
        return mirrorsTurret(blue, n) ? 2.0 * Turret.straightServoDeg - t : t;
    }

    /** Hood servo angle of slot n before any fix. */
    public static double hoodBase(boolean blue, int n) {
        return tunedHood(n);
    }

    public static boolean baseSet(int n) {
        return n <= 2 ? cornerSet : n == 3 ? flowerASet : flowerBSet;
    }

    // ---------- the worked out values ----------

    public static double x(boolean blue, int n) {
        return Field.x(baseX(n), flipsX(blue, n));
    }

    public static double y(boolean blue, int n) {
        return Field.y(baseY(n), flipsY(blue, n));
    }

    public static double headingDeg(boolean blue, int n) {
        return Field.headingDeg(baseHeading(n), flipsX(blue, n), flipsY(blue, n));
    }

    public static double turret(boolean blue, int n) {
        return turretBase(blue, n) + adjTurret(blue, n);
    }

    public static double hood(boolean blue, int n) {
        return hoodBase(blue, n) + adjHood(blue, n);
    }

    /** True when the servo angle of the slot is outside the turret's travel (a mirrored angle can be). */
    public static boolean turretOutOfRange(boolean blue, int n) {
        double t = turret(blue, n);
        return t < Math.min(Turret.minServoDeg, Turret.maxServoDeg) || t > Math.max(Turret.minServoDeg, Turret.maxServoDeg);
    }

    /** Slot n exists: its tuned preset is saved and the slot is not switched off. */
    public static boolean isSet(boolean blue, int n) {
        return n >= 1 && n <= COUNT && baseSet(n) && use(blue, n);
    }

    public static boolean use(boolean blue, int n) {
        if (blue) {
            switch (n) {
                case 1: return blueUse1;
                case 2: return blueUse2;
                case 3: return blueUse3;
                case 4: return blueUse4;
            }
        } else {
            switch (n) {
                case 1: return redUse1;
                case 2: return redUse2;
                case 3: return redUse3;
                case 4: return redUse4;
            }
        }
        return false;
    }

    public static double adjTurret(boolean blue, int n) {
        if (blue) {
            switch (n) {
                case 1: return blueAdj1Turret;
                case 2: return blueAdj2Turret;
                case 3: return blueAdj3Turret;
                case 4: return blueAdj4Turret;
            }
        } else {
            switch (n) {
                case 1: return redAdj1Turret;
                case 2: return redAdj2Turret;
                case 3: return redAdj3Turret;
                case 4: return redAdj4Turret;
            }
        }
        return 0;
    }

    public static double adjHood(boolean blue, int n) {
        if (blue) {
            switch (n) {
                case 1: return blueAdj1Hood;
                case 2: return blueAdj2Hood;
                case 3: return blueAdj3Hood;
                case 4: return blueAdj4Hood;
            }
        } else {
            switch (n) {
                case 1: return redAdj1Hood;
                case 2: return redAdj2Hood;
                case 3: return redAdj3Hood;
                case 4: return redAdj4Hood;
            }
        }
        return 0;
    }

    public static void setAdjust(boolean blue, int n, double turretAdj, double hoodAdj) {
        if (blue) {
            switch (n) {
                case 1: blueAdj1Turret = turretAdj; blueAdj1Hood = hoodAdj; break;
                case 2: blueAdj2Turret = turretAdj; blueAdj2Hood = hoodAdj; break;
                case 3: blueAdj3Turret = turretAdj; blueAdj3Hood = hoodAdj; break;
                case 4: blueAdj4Turret = turretAdj; blueAdj4Hood = hoodAdj; break;
            }
        } else {
            switch (n) {
                case 1: redAdj1Turret = turretAdj; redAdj1Hood = hoodAdj; break;
                case 2: redAdj2Turret = turretAdj; redAdj2Hood = hoodAdj; break;
                case 3: redAdj3Turret = turretAdj; redAdj3Hood = hoodAdj; break;
                case 4: redAdj4Turret = turretAdj; redAdj4Hood = hoodAdj; break;
            }
        }
    }

    // ---------- saving the 3 tuned presets ----------

    public static void setCorner(double x, double y, double headingDeg, double turret, double hood) {
        cornerX = x; cornerY = y; cornerHeading = headingDeg; cornerTurret = turret; cornerHood = hood; cornerSet = true;
    }

    public static void setFlower(boolean a, double x, double y, double headingDeg, double turret, double hood) {
        if (a) {
            flowerAX = x; flowerAY = y; flowerAHeading = headingDeg; flowerATurret = turret; flowerAHood = hood; flowerASet = true;
        } else {
            flowerBX = x; flowerBY = y; flowerBHeading = headingDeg; flowerBTurret = turret; flowerBHood = hood; flowerBSet = true;
        }
    }

    // ---------- choosing a slot ----------

    public static int countSet(boolean blue) {
        int c = 0;
        for (int n = 1; n <= COUNT; n++) if (isSet(blue, n)) c++;
        return c;
    }

    // the next existing slot after n in the given direction (+1 or -1), or n if no other slot exists
    public static int step(boolean blue, int n, int dir) {
        for (int i = 1; i <= COUNT; i++) {
            int m = ((n - 1 + dir * i) % COUNT + COUNT) % COUNT + 1;
            if (isSet(blue, m)) return m;
        }
        return n;
    }

    // the existing slot whose spot is closest to (x, y), or 0 if none exists
    public static int nearest(boolean blue, double x, double y) {
        int best = 0;
        double bestD = Double.POSITIVE_INFINITY;
        for (int n = 1; n <= COUNT; n++) {
            if (!isSet(blue, n)) continue;
            double d = Math.hypot(x(blue, n) - x, y(blue, n) - y);
            if (d < bestD) {
                bestD = d;
                best = n;
            }
        }
        return best;
    }

    // ---------- lines to paste into this file ----------

    public static String cornerLine() {
        return "public static double cornerX = " + r(cornerX) + ", cornerY = " + r(cornerY) + ", cornerHeading = " + r(cornerHeading)
                + ", cornerTurret = " + r(cornerTurret) + ", cornerHood = " + r(cornerHood)
                + "; public static boolean cornerSet = " + cornerSet + ";";
    }

    public static String flowerLine(boolean a) {
        String f = a ? "flowerA" : "flowerB";
        return "public static double " + f + "X = " + r(a ? flowerAX : flowerBX)
                + ", " + f + "Y = " + r(a ? flowerAY : flowerBY)
                + ", " + f + "Heading = " + r(a ? flowerAHeading : flowerBHeading)
                + ", " + f + "Turret = " + r(a ? flowerATurret : flowerBTurret)
                + ", " + f + "Hood = " + r(a ? flowerAHood : flowerBHood)
                + "; public static boolean " + f + "Set = " + (a ? flowerASet : flowerBSet) + ";";
    }

    public static String adjustLine(boolean blue, int n) {
        String a = (blue ? "blue" : "red") + "Adj" + n;
        return "public static double " + a + "Turret = " + r(adjTurret(blue, n)) + ", " + a + "Hood = " + r(adjHood(blue, n)) + ";";
    }

    private static double r(double v) {
        return Math.round(v * 10.0) / 10.0;
    }
}
