package org.firstinspires.ftc.teamcode;

import com.qualcomm.ftccommon.configuration.RobotConfigFile;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * The numbers that are DIFFERENT on each of our robots: where the odometry pods are, where the
 * camera is, and which way the Control Hub is mounted. Everything else is the same code.
 *
 * <p>HOW THE CODE KNOWS WHICH ROBOT IT IS ON: by the name of the active robot configuration.
 * On the Driver Station (... menu -> Configure Robot), name robot 1's configuration "Robot1"
 * and robot 2's configuration "Robot2". When any OpMode starts, the Driver Station shows which
 * robot's numbers it is using. A configuration with any other name uses Robot1's numbers and
 * says so on the Driver Station.</p>
 *
 * <p>TO CHANGE A NUMBER: change it in robot1() or robot2() below, then build and deploy.</p>
 */
public class RobotSettings {

    /** The robot configuration name this robot uses, e.g. "Robot1". */
    public String configName;

    // ---- goBILDA Pinpoint odometry pods (millimeters, measured from the CENTER of the robot) ----
    /** Forward pod (the one that measures driving forward): how far LEFT of center (+), or RIGHT (-). */
    public double forwardPodSidewaysMm;
    /** Strafe pod (the one that measures sliding sideways): how far FORWARD of center (+), or BACK (-). */
    public double strafePodForwardMm;
    /** Flip a pod to REVERSED if pushing the robot forward (or left) makes X (or Y) go DOWN. */
    public GoBildaPinpointDriver.EncoderDirection forwardPodDirection;
    public GoBildaPinpointDriver.EncoderDirection strafePodDirection;

    // ---- Camera ("Webcam 1"), measured from the CENTER of the robot to the camera lens ----
    /** How far FORWARD of center the lens is, in inches (behind center = negative). */
    public double cameraForwardInches;
    /** How far LEFT of center the lens is, in inches (right of center = negative). */
    public double cameraLeftInches;
    /** Which way the camera points: 0 = straight ahead, 90 = to the left, -90 = to the right, 180 = backward. */
    public double cameraTurnedLeftDegrees;

    // ---- Control Hub mounting (used by the IMU for field-centric driving) ----
    /** Which way the REV logo on the Control Hub faces. */
    public RevHubOrientationOnRobot.LogoFacingDirection hubLogoFacing;
    /** Which way the Control Hub's USB ports face. */
    public RevHubOrientationOnRobot.UsbFacingDirection hubUsbFacing;

    /** ROBOT 1: the first new mecanum robot (shooter, intakes, camera). */
    public static RobotSettings robot1() {
        RobotSettings s = new RobotSettings();
        s.configName = "Robot1";

        // Measured Dec 4 from the center of the robot: forward pod (right side, rolls front-back)
        // 190 mm RIGHT of center; sideways pod (left side, turned 90 deg) 2 mm FORWARD of center.
        s.forwardPodSidewaysMm = -190.0;
        s.strafePodForwardMm = 2.0;
        // Dec 4 push tests: pushing forward read X -24.85 in, pushing left read Y -25.20 in, so
        // both pods count backward on robot 1. REVERSED flips them.
        s.forwardPodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;
        s.strafePodDirection = GoBildaPinpointDriver.EncoderDirection.REVERSED;

        // TODO MEASURE: robot 1's camera position. Left at 0 for now, which means distances are
        //   measured from the camera lens, exactly like before. When you fill these in, distances
        //   are measured from the center of the robot instead, so RE-TUNE the shooter speed table
        //   (ShotController.SHOOTER_TABLE) with the Shooter Distance Tuner afterward.
        s.cameraForwardInches = 0.0;
        s.cameraLeftInches = 0.0;
        s.cameraTurnedLeftDegrees = 0.0;

        s.hubLogoFacing = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        s.hubUsbFacing = RevHubOrientationOnRobot.UsbFacingDirection.UP;
        return s;
    }

    /** ROBOT 2: the second new mecanum robot. */
    public static RobotSettings robot2() {
        RobotSettings s = new RobotSettings();
        s.configName = "Robot2";

        // Measured Dec 2: forward pod 2 mm LEFT of center, strafe pod 5 mm BACK of center.
        //   (Center = halfway between the front and back axles, 13.25 cm, and halfway between the
        //   left and right wheels, 19.75 cm.)
        // TODO CHECK: do the Pinpoint push test with the "Pinpoint Odometry" OpMode and the Robot2
        //   config: push the robot forward (X should go up) and to the left (Y should go up).
        //   Flip a direction to REVERSED if not.
        s.forwardPodSidewaysMm = 2.0;
        s.strafePodForwardMm = -5.0;
        s.forwardPodDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
        s.strafePodDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;

        // TODO MEASURE: robot 2's camera position (inches from the center of the robot).
        s.cameraForwardInches = 0.0;
        s.cameraLeftInches = 0.0;
        s.cameraTurnedLeftDegrees = 0.0;

        // TODO CHECK: how robot 2's Control Hub is mounted. COPIED FROM ROBOT 1 until checked.
        //   If field-centric driving goes the wrong way on robot 2, this is the first thing to fix.
        s.hubLogoFacing = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        s.hubUsbFacing = RevHubOrientationOnRobot.UsbFacingDirection.UP;
        return s;
    }

    /**
     * The settings for the robot this code is running on, picked by the active robot
     * configuration's name. Any name other than "Robot2" gets Robot1's numbers.
     */
    public static RobotSettings forThisRobot() {
        if (activeConfigName().equalsIgnoreCase(robot2().configName)) {
            return robot2();
        }
        return robot1();
    }

    /** A line for the Driver Station saying which robot's numbers are in use and why. */
    public static String describe() {
        String config = activeConfigName();
        RobotSettings settings = forThisRobot();
        if (config.equalsIgnoreCase(settings.configName)) {
            return "Robot settings: " + settings.configName;
        }
        return "Robot settings: " + settings.configName + " (config is named \"" + config
                + "\", not Robot1 or Robot2)";
    }

    /** The name of the active robot configuration on the Driver Station, or "" if unknown. */
    public static String activeConfigName() {
        try {
            RobotConfigFile active = new RobotConfigFileManager().getActiveConfig();
            return active == null ? "" : active.getName();
        } catch (RuntimeException e) {
            return "";
        }
    }
}
