package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Keeps track of where the robot is on the field with the Pinpoint, and works out how far away the
 * hive is and which way to turn to face it. The numbers it uses are in {@link FieldSettings}.
 *
 * <p>How the robot knows where it is:
 * <ol>
 *   <li>Spot1 and Spot2 tell the Pinpoint where they start (setStart).</li>
 *   <li>The Pinpoint tracks every move from there.</li>
 *   <li>At the end of the auto, the position is saved (savePose), and TeleopDrive picks it up
 *       (useSavedPose). Without an auto, the driver picks spot 1 or 2 before Start.</li>
 * </ol>
 * If none of that happened, the position is "unknown" and the robot shoots without aiming.</p>
 *
 * <p>On a robot without a Pinpoint, everything here does nothing and the position stays unknown.</p>
 */
public class FieldTracker {

    // Saved at the end of an auto so TeleopDrive can carry on from there. Static, so it survives
    // from one OpMode to the next (until the robot app restarts).
    private static double[] savedPose = null;   // {x, y, heading}
    private static FieldSettings.Alliance savedAlliance = null;

    private final GoBildaPinpointDriver odo;    // null when this robot has no Pinpoint
    private boolean known = false;              // true once we've told the Pinpoint where we are
    private String source = "unknown";          // where the position came from, for telemetry

    public FieldTracker(GoBildaPinpointDriver odo) {
        this.odo = odo;
    }

    public boolean hasPinpoint() {
        return odo != null;
    }

    /** True if we know where the robot is on the field. */
    public boolean isKnown() {
        return known && odo != null;
    }

    /** Where the position came from: "spot 1", "spot 2", "end of auto" or "unknown". */
    public String getSource() {
        return source;
    }

    /** Tell the Pinpoint the robot is sitting at spot 1 or 2 on this alliance. Call after Start. */
    public void setStart(FieldSettings.Alliance alliance, int spot) {
        FieldSettings.alliance = alliance;
        setPose(FieldSettings.startPose(alliance, spot));
        source = "spot " + spot;
    }

    /** True if an auto saved where it ended. */
    public static boolean hasSavedPose() {
        return savedPose != null;
    }

    /**
     * Carry on from where the last auto ended. Call after Start. The saved position is used up,
     * so a later TeleOp without an auto doesn't use an old one.
     */
    public void useSavedPose() {
        if (savedPose == null) return;
        if (savedAlliance != null) {
            FieldSettings.alliance = savedAlliance;
        }
        setPose(savedPose);
        source = "end of auto";
        savedPose = null;
    }

    /** Save where the robot is now, for TeleopDrive. Call at the end of an auto. */
    public void savePose() {
        if (!isKnown()) return;
        update();
        savedPose = new double[] {x(), y(), headingDeg()};
        savedAlliance = FieldSettings.alliance;
    }

    private void setPose(double[] pose) {
        if (odo == null) return;
        odo.setPosition(new Pose2D(DistanceUnit.INCH, pose[0], pose[1], AngleUnit.DEGREES, pose[2]));
        known = true;
    }

    /** Read the newest position from the Pinpoint. Call every loop. */
    public void update() {
        if (odo != null) {
            odo.update();
        }
    }

    public double x() {
        return odo == null ? 0 : odo.getPosition().getX(DistanceUnit.INCH);
    }

    public double y() {
        return odo == null ? 0 : odo.getPosition().getY(DistanceUnit.INCH);
    }

    /** Which way the robot's front points, in degrees (0 = toward the far wall, left is +). */
    public double headingDeg() {
        return odo == null ? 0 : odo.getPosition().getHeading(AngleUnit.DEGREES);
    }

    /** Inches from the center of the robot to a spot on the field (field coordinates). */
    public double distanceTo(double targetX, double targetY) {
        return Math.hypot(targetX - x(), targetY - y());
    }

    /** The heading (degrees) the robot needs to point its front at a spot on the field. */
    public double headingToDeg(double targetX, double targetY) {
        return Math.toDegrees(Math.atan2(targetY - y(), targetX - x()));
    }

    /** Inches from the center of the robot to the center of our hive. */
    public double hiveDistance() {
        double[] hive = FieldSettings.hive(FieldSettings.alliance);
        return distanceTo(hive[0], hive[1]);
    }

    /** The heading (degrees) the robot needs to face the hive. */
    public double hiveHeadingDeg() {
        double[] hive = FieldSettings.hive(FieldSettings.alliance);
        return headingToDeg(hive[0], hive[1]);
    }

    /** Degrees the robot must turn to face the hive (+ = turn left), from -180 to 180. */
    public double aimErrorDeg() {
        return angleDiff(hiveHeadingDeg(), headingDeg());
    }

    public boolean isAimed() {
        return Math.abs(aimErrorDeg()) <= FieldSettings.AIM_TOLERANCE_DEG;
    }

    /** The shooter speed for where the robot is now, from FieldSettings.FIELD_SPEED_TABLE. */
    public double shotSpeed() {
        return FieldSettings.FIELD_SPEED_TABLE.speedFor(hiveDistance());
    }

    /** True if field aiming is turned on and we know where the robot is. */
    public boolean canAim() {
        return FieldSettings.USE_FIELD_AIM && isKnown();
    }

    /**
     * Turn power for MecanumDrive.driveRobotCentric to fix an error of errorDeg (+ = need to turn
     * left). A positive turn power spins the robot RIGHT, so the sign is flipped.
     */
    public static double turnPowerFor(double errorDeg) {
        if (Math.abs(errorDeg) <= FieldSettings.AIM_TOLERANCE_DEG) {
            return 0;
        }
        double power = FieldSettings.AIM_KP * Math.abs(errorDeg);
        power = Math.max(FieldSettings.AIM_MIN_TURN, Math.min(FieldSettings.AIM_MAX_TURN, power));
        return errorDeg > 0 ? -power : power;
    }

    /** target - current, wrapped to -180..180 so it never turns the long way around. */
    public static double angleDiff(double targetDeg, double currentDeg) {
        double error = targetDeg - currentDeg;
        while (error > 180) error -= 360;
        while (error <= -180) error += 360;
        return error;
    }
}
