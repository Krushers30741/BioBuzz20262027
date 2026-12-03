package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Pinpoint Odometry", group = "Odometry")
public class PinpointOdometryOpMode extends LinearOpMode {

    private GoBildaPinpointDriver odo;

    // No constructor here on purpose: the Driver Station can only open an OpMode that has none
    // (or one with no arguments). The old one took (HardwareMap, Telemetry), so it wouldn't open.

    @Override
    public void runOpMode() {
        odo = setUp(hardwareMap);

        telemetry.addLine(RobotSettings.describe());
        telemetry.addLine("Pinpoint Ready!");
        if (!MecanumDrive.lastDriveReport.isEmpty()) {
            telemetry.addLine("Last " + MecanumDrive.lastDriveReport);
        }
        telemetry.update();

        waitForStart();

        // The Pinpoint keeps its raw pod counts between OpModes, so count from here.
        odo.update();
        int startCountX = odo.getEncoderX();
        int startCountY = odo.getEncoderY();

        while (opModeIsActive()) {
            // Pull the newest X, Y, and heading data from the board
            odo.update();

            Pose2D pos = odo.getPosition();
            double xInches = pos.getX(DistanceUnit.INCH);
            double yInches = pos.getY(DistanceUnit.INCH);
            double headingDeg = pos.getHeading(AngleUnit.DEGREES);

            telemetry.addData("Status", odo.getDeviceStatus());
            telemetry.addData("X (in)", "%.2f", xInches);
            telemetry.addData("Y (in)", "%.2f", yInches);
            telemetry.addData("Heading (deg)", "%.2f", headingDeg);
            // Pod counts since Start was pressed. 4-bar pods: about 505 per inch (11,900 per 23.5 in square).
            telemetry.addData("Pod counts since Start X / Y", "%d / %d",
                    odo.getEncoderX() - startCountX, odo.getEncoderY() - startCountY);
            telemetry.update();
        }
    }

    /**
     * Sets up the Pinpoint with this robot's pod settings (from RobotSettings). Used by this OpMode and by
     * FTC30741Base.initOdometry(), so both use the same numbers. Keep the robot still while it runs.
     */
    public static GoBildaPinpointDriver setUp(HardwareMap hardwareMap) {
        // 1. Map the Pinpoint (plug into I2C Port 1, 2, or 3 — NOT Port 0)
        GoBildaPinpointDriver odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Each robot has its pods in different places, so the numbers live in RobotSettings.java.
        RobotSettings robot = RobotSettings.forThisRobot();

        // 2. Set pod offsets from the center of the robot (in millimeters)
        // xOffset: sideways distance of the forward pod (Left is +, Right is -)
        // yOffset: forward/back distance of the strafe pod (Forward is +, Back is -)
        odo.setOffsets(robot.forwardPodSidewaysMm, robot.strafePodForwardMm, DistanceUnit.MM);

        // 3. Pick your exact goBILDA pod model (or change to goBILDA_SWINGARM_POD)
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        // 4. Set encoder directions (flip to REVERSED in RobotSettings if X or Y counts backward)
        odo.setEncoderDirections(robot.forwardPodDirection, robot.strafePodDirection);

        // 5. Reset position and calibrate the internal IMU (keep robot still!)
        odo.resetPosAndIMU();
        return odo;
    }
}

