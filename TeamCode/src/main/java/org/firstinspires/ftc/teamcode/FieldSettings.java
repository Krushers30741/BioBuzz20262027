package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.ShotController.SHOOTER_SPEED;

import com.acmerobotics.dashboard.config.Config;

/**
 * WHERE THINGS ARE ON THE FIELD: the two starting spots, the hive, and the shooter speed for each
 * distance from the hive. The Pinpoint uses these to know where the robot is, so the robot can turn
 * to face the hive and pick its shooter speed when the driver presses the left bumper.
 *
 * <p>HOW TO MEASURE (inches and degrees):</p>
 * <ul>
 *   <li>0,0 is the CENTER of the field.</li>
 *   <li>+X points from the audience side toward the far wall. +Y points LEFT when you stand at
 *       the audience side looking at the far wall. So a spot on your right has a minus Y.</li>
 *   <li>Heading: 0 = the robot's FRONT points along +X (toward the far wall). 90 = it points
 *       along +Y. Turning LEFT makes the heading bigger.</li>
 *   <li>Measure to the CENTER of the robot, not its bumper.</li>
 *   <li>Only measure the RED side. Blue is the mirror image: same X, Y flipped (-Y), heading
 *       flipped (-heading). If your field isn't mirrored like that, tell your coach.</li>
 * </ul>
 *
 * <p>Nothing here changes how the robot shoots until USE_FIELD_AIM is true. Until then the robot
 * shoots at ShotController.SHOOTER_SPEED (1360) without turning, like before.</p>
 *
 * <p>All the numbers are {@code @Config}: you can try them live in FTC Dashboard under
 * FieldSettings, but they reset when the app restarts. Type the good ones in here.</p>
 */
@Config
public class FieldSettings {

    // ---- MASTER SWITCH ----
    // TODO KIDS: set this to true once SPOT 1, SPOT 2, the HIVE and FIELD_SPEED_TABLE below have
    //   real, measured numbers. Until then the left bumper shoots at 1360 without turning.
    public static boolean USE_FIELD_AIM = false;

    // ---- SPOT 1 start (RED side). Spot1 auto starts here. ----
    // TODO KIDS MEASURE: where the CENTER of the robot is when it starts at spot 1 (inches).
    public static double RED_SPOT1_X = 0;
    public static double RED_SPOT1_Y = 0;
    // TODO KIDS MEASURE: which way the robot's FRONT faces at spot 1 (degrees, see top of file).
    public static double RED_SPOT1_HEADING = 0;

    // ---- SPOT 2 start (RED side). Spot2 auto starts here. ----
    // TODO KIDS MEASURE: where the CENTER of the robot is when it starts at spot 2 (inches).
    public static double RED_SPOT2_X = 0;
    public static double RED_SPOT2_Y = 0;
    // TODO KIDS MEASURE: which way the robot's FRONT faces at spot 2 (degrees).
    public static double RED_SPOT2_HEADING = 0;

    // ---- The RED alliance's hive (the one red shoots into) ----
    // TODO KIDS MEASURE: the CENTER of the hive opening (inches).
    public static double RED_HIVE_X = 0;
    public static double RED_HIVE_Y = 0;

    // ---- Shooter speed from distance to the hive ----
    // Each row is {distance from the robot's center to the hive's center in inches, wheel speed in
    // ticks/second}, closest first. TeleopDrive shows "hive distance" on the Driver Station, so drive
    // to a spot, read the distance, and try speeds there (change ShotController.SHOOTER_SPEED live in
    // Dashboard while USE_FIELD_AIM is false). Between rows the speed is blended (see
    // ShooterSpeedTable); closer than the first row or farther than the last uses that row's speed.
    public static final ShooterSpeedTable FIELD_SPEED_TABLE = new ShooterSpeedTable(new double[][] {
            // TODO KIDS: replace the 0 with the "hive distance" TeleopDrive shows when the robot is
            //   backed up to the wall in front of the hive (1360 is the best speed found there).
            {0, SHOOTER_SPEED},
            // TODO KIDS: add 2 to 4 more rows from farther spots, e.g. {60, 1450}, {84, 1550},
            //   each with the best speed you found there. Distances must get bigger row by row.
    });

    // ---- Aiming (turning to face the hive). These are starting guesses; tune in Dashboard. ----
    // Aimed = pointing within this many degrees of the hive.
    public static double AIM_TOLERANCE_DEG = 3;
    // Turn power per degree off. 20 degrees off * 0.015 = 0.3 turn power.
    public static double AIM_KP = 0.015;
    // The smallest turn power that still moves the robot (so it doesn't stall 4 degrees off).
    public static double AIM_MIN_TURN = 0.08;
    // The fastest it turns while aiming.
    public static double AIM_MAX_TURN = 0.5;
    // If it isn't aimed after this long, shoot anyway.
    public static double AIM_TIMEOUT_MS = 1500;

    /** Which alliance we are on. Picked on the gamepad before Start (X = blue, B = red). */
    public enum Alliance { RED, BLUE }

    /** The alliance picked last. It stays picked for the next OpMode until the app restarts. */
    public static Alliance alliance = Alliance.BLUE;

    /** True if the spots and hive look measured (not all still 0). */
    public static boolean looksMeasured() {
        return RED_HIVE_X != 0 || RED_HIVE_Y != 0;
    }

    /** Start position {x, y, heading} for spot 1 or 2 on this alliance. */
    public static double[] startPose(Alliance a, int spot) {
        double x = spot == 2 ? RED_SPOT2_X : RED_SPOT1_X;
        double y = spot == 2 ? RED_SPOT2_Y : RED_SPOT1_Y;
        double heading = spot == 2 ? RED_SPOT2_HEADING : RED_SPOT1_HEADING;
        return mirror(a, x, y, heading);
    }

    /** Hive center {x, y} for this alliance. */
    public static double[] hive(Alliance a) {
        double[] p = mirror(a, RED_HIVE_X, RED_HIVE_Y, 0);
        return new double[] {p[0], p[1]};
    }

    /** A spot measured on the RED side, turned into this alliance's spot {x, y}. */
    public static double[] forAlliance(Alliance a, double redX, double redY) {
        double[] p = mirror(a, redX, redY, 0);
        return new double[] {p[0], p[1]};
    }

    /** Blue is red flipped across the X axis: same X, -Y, -heading. */
    private static double[] mirror(Alliance a, double x, double y, double heading) {
        if (a == Alliance.BLUE) {
            return new double[] {x, -y, -heading};
        }
        return new double[] {x, y, heading};
    }
}
