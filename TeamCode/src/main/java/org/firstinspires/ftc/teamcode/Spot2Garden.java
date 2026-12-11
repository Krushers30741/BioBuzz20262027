package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Config
@Autonomous(name = "Spot2 - Go under and intake garden", group = "Autos")
public class Spot2Garden extends FTC30741Base {
public static int EXPOSURE = 6;
public static int GAIN = 25;
// Total seconds for the shot, spin-up included. Tune live in Dashboard under Spot2.
public static double SHOOT_SECONDS = 12.0;

    @Override
    public void runOpMode() throws InterruptedException {
        // Drive, outside intake ("Intake"), shooter ("shooter" + "shooter2") and inside intake
        // ("flapper"). Parts missing from the configuration just do nothing (robot 2).
        initOpMode(true, true, true, true, false);
        initVision();
        initOdometry();   // the Pinpoint: where the robot is on the field (see FieldSettings)
        vision.setManualExposure(EXPOSURE, GAIN);   // exposure ms, gain - robot is still when it reads the tag

        telemetry.addLine("");
        telemetry.update();
        // Before Start: X = blue, B = red. The robot starts at spot 2.
        int spot = waitForStartPickingField(false, 2);
        startFieldTracking(spot);
        double giveUpTime = now() + 30.0;

        if (opModeIsActive() && now() < giveUpTime) {
            // Wait up to 15 seconds for a tag, but quit right away if Stop is pressed.
            while (opModeIsActive() && !vision.hasSpot2() && now() < giveUpTime - 10) {
                telemetry.addLine("Tag Not Found");
                telemetry.update();
            }
            if (vision.hasSpot2()) {
                if(shooter!=null) {
                    shooter.setFloat();

                }

                // Spin up, feed the balls (pausing/kicking on speed dips), then stop - see ShotController.
                if(shooter!=null) {
                    intake.setPower(0.5);
                    // With field aiming on (FieldSettings.USE_FIELD_AIM), it turns to the hive first.
                    shootAtHive(new ShotController(shooter, conveyor, vision, intake), SHOOT_SECONDS);
                }
            }
            drive.driveSquares(0.6, 0, -0.75, 0, this::opModeIsActive);
            recordLeg("0.6 squares sideways");
            drive.driveSquares(5.0, 0.75, 0, 0, this::opModeIsActive);
            recordLeg("5.0 squares forward");
            drive.driveSquares(2.6, 0, 0.75, 0, this::opModeIsActive);
            recordLeg("2.6 squares sideways");
            drive.driveSquares(0.5, 0.75, 0, 0, this::opModeIsActive);
            recordLeg("0.5 squares forward");
            drive.driveSquares(0.2, 0, -0.75, 0, this::opModeIsActive);
            recordLeg("0.2 squares sideways");
            drive.driveSquares(4.5, -0.75, 0, 0, this::opModeIsActive);
            recordLeg("4.5 squares backwards");
            telemetry.update();
        }


        drive.driveRobotCentric(0, 0, 0);

        // Remember where the robot ended, so TeleopDrive carries on from here.
        field.savePose();

        // Release the camera and its stream so the next OpMode can use them.
        vision.close();

        // Keep how each leg went (and why, if a drive stopped early) on screen until Stop.
        showResultsUntilStop("Spot 2 complete!");
    }
}
