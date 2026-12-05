package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Config

@Autonomous(name = "Spot1 - shoot all four Pollen", group = "Autos")
public class Spot1 extends FTC30741Base {


// Total seconds for the shot, spin-up included. Tune live in Dashboard under Spot1.
public static double SHOOT_SECONDS = 7.0;

    @Override
    public void runOpMode() throws InterruptedException {
        // Drive, outside intake ("Intake"), shooter ("shooter" + "shooter2") and inside intake
        // ("flapper"). Parts missing from the configuration just do nothing (robot 2).
        initOpMode(true, true, true, true, false);
        initVision();
        initOdometry();   // the Pinpoint: where the robot is on the field (see FieldSettings)

        telemetry.addLine("");
        telemetry.update();
        // Before Start: X = blue, B = red. The robot starts at spot 1.
        int spot = waitForStartPickingField(false, 1);
        startFieldTracking(spot);

        double giveUpTime = now() + 30.0;

        if (opModeIsActive()) {
           // Spin up, feed the balls (pausing/kicking on speed dips), then stop - see ShotController.
            if(shooter!=null) {
                // With field aiming on (FieldSettings.USE_FIELD_AIM), it turns to the hive first.
                shootAtHive(new ShotController(shooter, conveyor, vision, intake), SHOOT_SECONDS);
            }
            if(intake!=null) {
                intake.setPower(0.5);
            }
            drive.driveTicks(drive.squares(0.3), 0.3, 0, 0, this::opModeIsActive);
            recordLeg("0.5 square forward");
           drive.driveTicks(drive.squares(1), 0, -0.3, 0, this::opModeIsActive);
            recordLeg("1.5 squares sideways");
           // drive.driveTicks(drive.driveSquares(.25, 0, 0,0));
            drive.driveTicks(drive.squares(3.5), 0.3, 0, 0, this::opModeIsActive);
            recordLeg("3.5 squares forward");

            if(intake!=null) {
                intake.setPower(0.0);
            }
            telemetry.update();
        }


        drive.driveRobotCentric(0, 0, 0);

        // Remember where the robot ended, so TeleopDrive carries on from here.
        field.savePose();

        // Keep how each leg went (and why, if a drive stopped early) on screen until Stop.
        showResultsUntilStop("Spot 1 complete!");


    }

}
