package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.TimeUnit;

/**
 * Sets up the webcam and the AprilTag detector, and gives the rest of the code a simple way to
 * ask "do you currently see tag number X, and if so, how far away and which way is it?"
 *
 * <p>Mirrors how {@link MecanumDrive} owns the drive motors: this class owns the camera and the
 * vision pipeline, so OpModes don't have to deal with VisionPortal/AprilTagProcessor setup
 * directly.</p>
 */
public class VisionSystem {
    public static final int DISTANCE_FROM_WALL = 65;
    // The tag the Exercises aim at. These are the real BIOBUZZ tags from our kit (36h11 family).
    // Official Hive tag IDs: red 0-7, blue 38-45. Change this to aim at a different tag.
    public static final int PRACTICE_TAG_ID = 39;
    // Official BIOBUZZ tags are 3.25 in. squares - MEASURE the black square on our kit tags
    // and change this if it is different, or range readings will be wrong.
    public static final double PRACTICE_TAG_SIZE_INCHES = 3.25;

    // Camera resolution - the one the lens calibration below was done at (640x480, MJPEG).
    // Don't change without recalibrating.
    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    // TEMPORARY DEBUG SWITCH: set to false to run the camera with NO AprilTag detector attached
    // (exactly like the Camera Frame Capture utility). If the stream and camera FPS work with it
    // false but not true, the AprilTag detector is what's stopping the camera. Set back to true
    // when done.
    private static final boolean ATTACH_APRILTAG = true;

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private final String libraryIds;   // debug: every tag ID the detector has size info for
    private final RobotSettings robot = RobotSettings.forThisRobot();   // where this robot's camera is
    public boolean hasSpot2(){
      if(findTag(38)!=null){
          return true;
      } else if(findTag(39)!=null){
          return true;
      } else if(findTag(40)!=null){
          return true;
      } else if(findTag(41)!=null){
          return true;
      } else if(findTag(30)!=null){
          return true;
      } else if(findTag(31)!=null){
          return true;
      } else if(findTag(32)!=null){
          return true;
      } else if(findTag(33)!=null) {
          return true;
      } else{
          return false;
      }
    }


    public VisionSystem(HardwareMap hardwareMap) {
        // Start from the SDK's official library for this season's field tags.
        AprilTagLibrary official = AprilTagGameDatabase.getCurrentGameTagLibrary();

        // The SDK's library already has the BIOBUZZ tags - trying to add one again throws
        // "attempting to add a tag that already exists" - so use it as is.
        // Rename each tag to include its ID (e.g. "BLUE AUDIENCE 38") so the label drawn on the
        // camera stream shows exactly which tag it is. Same tags and sizes, just a clearer name.
        AprilTagLibrary.Builder libraryBuilder = new AprilTagLibrary.Builder();
        Set<Integer> haveIds = new HashSet<>();
        for (AprilTagMetadata tag : official.getAllTags()) {
            libraryBuilder.addTag(new AprilTagMetadata(
                    tag.id, tag.name + " " + tag.id, tag.tagsize, tag.distanceUnit));
            haveIds.add(tag.id);
        }
        // The arena has 16 tags, IDs 30-45, all 3.25 in. If the official library is missing any
        // of them, add them ourselves - a tag with no size info can be SEEN but not measured
        // (metadata=NO, pose=NO). The haveIds check avoids "tag already exists".
        for (int id = 30; id <= 45; id++) {
            if (!haveIds.contains(id)) {
                libraryBuilder.addTag(new AprilTagMetadata(
                        id, (id <= 37 ? "RED " : "BLUE ") + id,
                        PRACTICE_TAG_SIZE_INCHES, DistanceUnit.INCH));
            }
        }
        AprilTagLibrary library = libraryBuilder.build();

        StringBuilder ids = new StringBuilder();
        for (AprilTagMetadata tag : library.getAllTags()) {
          ids.append(tag.id).append(' ');
        }
        libraryIds = ids.toString().trim();

        // Lens calibration values from our 3DF Zephyr calibration (calibration.xml).
        // Calibrated at 640x480 MJPEG - the exact mode the camera runs in below. If you change the
        // resolution or stream format, recalibrate (UtilityCameraFrameCapture must match too).
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(library)
                .setLensIntrinsics(
                        556.127568443, 556.127568443,
                        323.935991972, 243.657891233)
                .build();

        // TODO: make sure your robot configuration (Driver Station app -> Configure Robot) has
        //   a webcam named exactly "Webcam 1", or change the name below to match.
        VisionPortal.Builder portalBuilder = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                // Same stream format the Camera Frame Capture utility uses (it works with this camera).
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG);  //was YUY2
        if (ATTACH_APRILTAG) {
            portalBuilder.addProcessor(aprilTag);
        }
        visionPortal = portalBuilder.build();

        // Lower decimation = the detector looks at more detail, so it can find small tags (ours are
        // 3.25 in.) from farther away. Default is 3. At 640x480 we MUST use 1: with 2 the detector
        // does not see our tags at all (tested). 1 at 640x480 is about the same amount of work as
        // 2 at 1280x720.
        aprilTag.setDecimation(1);

        // Show the camera on the Driver Station ("Camera Stream" in the ... menu) and on FTC
        // Dashboard - same as the Camera Frame Capture utility does. Without this, the stream
        // doesn't appear for OpModes that use VisionSystem.
        CameraStreamServer.getInstance().setSource(visionPortal);
        FtcDashboard.getInstance().startCameraStream(visionPortal, 30);

    }

    /**
     * Sets the camera to manual exposure and gain. Call it right after initVision(), before
     * waitForStart(). Short exposure = sharper tags while moving but a darker picture (raise gain
     * to compensate); long exposure = brighter but blurs when the robot moves. Waits up to 3
     * seconds for the camera to start streaming first, because the SDK only allows this then.
     *
     * @param exposureMs exposure time in milliseconds (e.g. 6 while moving, 15 when still)
     * @param gain       camera gain (e.g. 250 with a short exposure, 100 with a longer one)
     * @return true if the settings were applied
     */
    public boolean setManualExposure(int exposureMs, int gain) {
        long end = System.currentTimeMillis() + 3000;
        while (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING
                && System.currentTimeMillis() < end) {
            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
        }
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return false;
        }
        ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
        exposure.setMode(ExposureControl.Mode.Manual);
        exposure.setExposure(exposureMs, TimeUnit.MILLISECONDS);
        GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
        gainControl.setGain(gain);
        return true;
    }

    public boolean hasSpotTwoTags(){
        if(findTag(38)!=null){
            return true;
        } else if (findTag(39)!=null) {
            return true;
        }else if (findTag(40)!=null) {
            return true;
        }else if (findTag(41)!=null) {
            return true;
        }else if (findTag(30)!=null) {
            return true;
        }else if (findTag(31)!=null) {
            return true;
        }else if (findTag(32)!=null) {
            return true;
        }else if (findTag(33)!=null) {
            return true;
        }else {
            return false;
        }


        }
    /** Every AprilTag the camera can currently see that it also recognizes (has size info for). */
    public List<AprilTagDetection> getDetections() {
        return aprilTag.getDetections();
    }

    /**
     * Looks for one specific tag ID among everything currently visible.
     *
     * <p>SDK 12.0 note: {@link #getDetections()} can hand back either a plain single-tag
     * detection or a "cluster" detection (several tags treated as one group) - only the single
     * kind ({@link AprilTagSingleDetection}) has an .id field, so we check which kind each one
     * is before looking at its ID.</p>
     *
     * @param tagId the tag ID to look for (e.g. {@link #PRACTICE_TAG_ID})
     * @return that tag's detection (with id and range/bearing/yaw filled in), or null if it
     *         isn't visible right now
     */
    public AprilTagSingleDetection findTag(int tagId) {
        for (AprilTagDetection detection : getDetections()) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (single.metadata != null && single.id == tagId) {
                    return single;
                }
            }
        }
        return null;
    }

    /** Debug: the tag IDs the library knows (only these get a name and a range/bearing). */
    public String getLibraryIds() {
        return libraryIds;
    }

    /** Camera status, e.g. STREAMING. Anything else (or an error) means the camera isn't delivering images. */
    public String getCameraState() {
        return String.valueOf(visionPortal.getCameraState());
    }
    public int getDistanceDiff(int tagId) {
        AprilTagSingleDetection tagInfo = findTag(tagId);

        if (tagInfo != null && tagInfo.ftcPose != null) {
            // Option A: Use straight-line distance (Range)
            return DISTANCE_FROM_WALL - (int) tagInfo.ftcPose.range;
        }
        return 0;
    }

    /** Frames per second the camera is delivering. Near 0 means images aren't arriving. */
    public float getFps() {
        return visionPortal.getFps();
    }

    /**
     * Debug text describing every detection the camera reports: its type, ID, and whether it has
     * size info (metadata) and a measured pose (range/bearing). Shows exactly why findTag() would
     * or wouldn't return a tag.
     */
    public String getSeenIds() {
        StringBuilder sb = new StringBuilder();
        for (AprilTagDetection d : getDetections()) {
            sb.append(d.getClass().getSimpleName()).append('[');
            if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) d;
                sb.append("id=").append(single.id).append(' ');
                sb.append("metadata=").append(single.metadata != null ? "yes" : "NO").append(' ');
            }
            sb.append("pose=").append(d.ftcPose != null ? "yes" : "NO").append("] ");
        }
        return sb.length() == 0 ? "none" : sb.toString().trim();
    }

    /** Call when the OpMode ends, so the camera and stream are released for the next OpMode. */
    public void close() {
        CameraStreamServer.getInstance().setSource(null);
        FtcDashboard.getInstance().stopCameraStream();
        visionPortal.close();
    }
    public List<Integer> redTags(){
        List<Integer>red=new ArrayList<>();
        red.add(34);
        red.add(35);
        red.add(36);
        red.add(37);
        red.add(42);
        red.add(43);
        red.add(44);
        red.add(45);
return red;
    }
    public List<Integer> blueTags(){
        List<Integer>blue=new ArrayList<>();
        blue.add(38);
        blue.add(39);
        blue.add(40);
        blue.add(41);
        blue.add(30);
        blue.add(31);
        blue.add(32);
        blue.add(33);
        return blue;
    }
    public double mathDistance(String color,double maxDistance, double maxSpeed){
       double distancePercent = (getCurrentDistance(color)*100)/maxDistance;
       double speedPercent = 2 * (100 - distancePercent);
       return (getCurrentDistance(color)*100)/maxDistance;
    }
    /**
     * How far a tag is from the CENTER of the robot (inches, flat on the floor), using where this
     * robot's camera is (RobotSettings). The camera itself only knows how far the tag is from
     * the camera lens: ftcPose.x = how far right of the lens, ftcPose.y = how far out in front.
     * With the camera numbers at 0, this is the same as the distance from the lens.
     */
    public double distanceFromRobotCenter(AprilTagSingleDetection tag) {
        double right = tag.ftcPose.x;   // tag is this far to the camera's right
        double out = tag.ftcPose.y;     // and this far out in front of the camera

        // Turn the camera's view into the robot's view (forward and left), then add where the
        // camera sits on the robot.
        double turn = Math.toRadians(robot.cameraTurnedLeftDegrees);
        double forward = robot.cameraForwardInches + out * Math.cos(turn) + right * Math.sin(turn);
        double left = robot.cameraLeftInches + out * Math.sin(turn) - right * Math.cos(turn);
        return Math.hypot(forward, left);
    }

    public double getCurrentDistance(String color){
        List<Integer> tagColor;
        if(color.equals("red")){
            tagColor=redTags();
        } else {
            tagColor=blueTags();
        }
        for ( int tag:tagColor) {
            AprilTagSingleDetection single = findTag(tag);
            if (single!=null && single.ftcPose!=null){
                return distanceFromRobotCenter(single);
           }
        }
        return 0;
    }
}

