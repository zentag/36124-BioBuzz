package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.Optional;
import java.util.OptionalDouble;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

public class Vision {
  // the pollen hunting camera isn't on the robot right now. while this is false the camera isn't
  // looked up in the hardware map and nothing tries to use it
  public static final boolean INTAKE_CAM_ENABLED = false;

  private final Telemetry telemetry;
  private final Drivetrain drivetrain;
  private final Robot.RobotSide robotSide;
  private final HuskyLens intakeCam;
  private final HuskyLens tagCam;
  private final HuskyLens hopperCam;

  public Vision(
      HardwareMap hardwareMap,
      Telemetry telemetry,
      Drivetrain drivetrain,
      Robot.RobotSide robotSide) {
    this.telemetry = telemetry;
    this.drivetrain = drivetrain;
    this.robotSide = robotSide;
    intakeCam = INTAKE_CAM_ENABLED ? hardwareMap.get(HuskyLens.class, "intake_cam") : null;
    tagCam = hardwareMap.get(HuskyLens.class, "tag_cam");
    hopperCam = hardwareMap.get(HuskyLens.class, "hopper_cam");
    tagCam.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
  }

  public OptionalDouble getBiggestPollenDirection() {
    if (!INTAKE_CAM_ENABLED) return OptionalDouble.empty();
    HuskyLens.Block[] blocks = intakeCam.blocks();
    if (blocks.length == 0) return OptionalDouble.empty();
    int bestScore = 0;
    HuskyLens.Block primaryBlock = blocks[0];
    for (int i = 0; i < blocks.length; i++) {
      int area = blocks[i].width * blocks[i].height;
      int score = area;
      if (score > bestScore) {
        primaryBlock = blocks[i];
        bestScore = score;
      }
      /*
       * Here inside the FOR loop, you could save or evaluate specific info for the currently recognized Bounding Box:
       * - blocks[i].width and blocks[i].height   (size of box, in pixels)
       * - blocks[i].left and blocks[i].top       (edges of box)
       * - blocks[i].x and blocks[i].y            (center location)
       * - blocks[i].id                           (Color ID)
       *
       * These values have Java type int (integer).
       */
    }
    telemetry.addData("block", primaryBlock);
    int screenWidth = 240;
    int distanceFromCenter = primaryBlock.y - (screenWidth / 2);
    double halfOfCameraFOVRadians = Math.toRadians(60 / 2);
    double thetaRadians =
        Math.atan((2 * distanceFromCenter * Math.tan(halfOfCameraFOVRadians)) / screenWidth);
    double thetaDegrees = Math.toDegrees(thetaRadians);
    telemetry.addData("relative angle", thetaDegrees);
    return OptionalDouble.of(thetaRadians + drivetrain.getPose().heading());
  }

  public boolean isHopperEmpty() {
    int LOOP_ITERATIONS = 3;
    for (int i = 0; i < LOOP_ITERATIONS; i++) {
      HuskyLens.Block[] blocks = hopperCam.blocks();
      if (blocks.length != 0) return false;
    }
    return true;
  }
  // AprilTag IDs on each CELL of the HIVEs (competition manual section 9.9, figure 9-17)
  private static final int RED_FAR_FIRST_TAG = 30; // 30-33
  private static final int RED_AUDIENCE_FIRST_TAG = 34; // 34-37
  private static final int BLUE_AUDIENCE_FIRST_TAG = 38; // 38-41
  private static final int BLUE_FAR_FIRST_TAG = 42; // 42-45

  // the HuskyLens reports the order a tag was learned in, not its real AprilTag ID.
  // learn tags 30 to 45 in order so that learned ID 1 is tag 30, ID 2 is tag 31 and so on
  private static final int LEARNED_ID_TO_TAG_ID = 29;

  // TODO: measure these on the robot
  private static final double TAG_CAM_HEIGHT_INCHES = 12.5;
  private static final double TAG_CAM_PITCH_DEGREES = 30; // how far the camera tilts up
  private static final double TAG_CAM_HORIZONTAL_FOV_DEGREES = 50;
  private static final int TAG_CAM_SCREEN_WIDTH = 320;
  private static final int TAG_CAM_SCREEN_HEIGHT = 240;
  private static final double TAG_SIZE_INCHES = 3.25;

  // a tipped HIVE is tilted about 30 degrees, which puts the raised CELL's tags about 49 inches
  // above the tiles and the lowered CELL's tags about 34 inches up
  private static final double RAISED_CELL_MIN_HEIGHT_INCHES = 49;

  // TODO: check on the field. the field is the same after a 180 degree turn, so if blue's far
  //  CELL is the one towards its flower then red's audience CELL is the one towards red's flower
  private static final boolean BLUE_FAR_CELL_IS_TOWARDS_FLOWER = false;

  // everything the tag cam sees right now, before any filtering. for debugging
  public HuskyLens.Block[] getTagBlocks() {
    return tagCam.blocks();
  }

  public static int learnedIdToTagId(int learnedId) {
    return learnedId + LEARNED_ID_TO_TAG_ID;
  }

  // how many times getConfirmedHiveDirection reads the camera, and how far apart. the HuskyLens
  // only updates about every 33 ms, so reads closer together would just see the same frame
  private static final int CONFIRM_READS = 5;
  private static final long CONFIRM_READ_SPACING_MS = 40;

  // reads the HIVE direction several times and returns it only if most reads agree, so one bad
  // frame can't flip the answer. empty if no tags were seen or the reads disagree.
  // blocks for about CONFIRM_READS * CONFIRM_READ_SPACING_MS (200 ms), so call it while the robot
  // is stopped (init_loop, or right before a shot), not every loop
  public Optional<Robot.HiveTippedUp> getConfirmedHiveDirection() {
    int towardsFlower = 0;
    int awayFromFlower = 0;

    for (int i = 0; i < CONFIRM_READS; i++) {
      if (i > 0) {
        try {
          Thread.sleep(CONFIRM_READ_SPACING_MS);
        } catch (InterruptedException e) {
          // the OpMode is stopping: give up and keep whatever was decided before
          Thread.currentThread().interrupt();
          return Optional.empty();
        }
      }

      Optional<Robot.HiveTippedUp> reading = getHiveDirection();
      if (!reading.isPresent()) continue;
      if (reading.get() == Robot.HiveTippedUp.TOWARDS_FLOWER) {
        towardsFlower++;
      } else {
        awayFromFlower++;
      }
    }

    // a majority of all the reads, not just of the ones that saw a tag
    int needed = CONFIRM_READS / 2 + 1;
    telemetry.addData("hive confirm", "towards %d  away %d  (need %d)", towardsFlower, awayFromFlower, needed);
    if (towardsFlower >= needed) return Optional.of(Robot.HiveTippedUp.TOWARDS_FLOWER);
    if (awayFromFlower >= needed) return Optional.of(Robot.HiveTippedUp.AWAY_FROM_FLOWER);
    return Optional.empty();
  }

  public Optional<Robot.HiveTippedUp> getHiveDirection() {
    int farFirstTag = robotSide == Robot.RobotSide.RED ? RED_FAR_FIRST_TAG : BLUE_FAR_FIRST_TAG;
    int audienceFirstTag =
        robotSide == Robot.RobotSide.RED ? RED_AUDIENCE_FIRST_TAG : BLUE_AUDIENCE_FIRST_TAG;

    // the HIVE is rigid, so one tag is enough to tell which way it's tipped.
    // use the biggest of our HIVE's tags since it's the closest and gives the best distance
    HuskyLens.Block bestBlock = null;
    boolean bestIsFarCell = false;
    for (HuskyLens.Block block : tagCam.blocks()) {
      int tagId = block.id + LEARNED_ID_TO_TAG_ID;
      boolean isFarCell = tagId >= farFirstTag && tagId < farFirstTag + 4;
      boolean isAudienceCell = tagId >= audienceFirstTag && tagId < audienceFirstTag + 4;
      if (!isFarCell && !isAudienceCell) continue;
      if (bestBlock == null || block.width > bestBlock.width) {
        bestBlock = block;
        bestIsFarCell = isFarCell;
      }
    }
    if (bestBlock == null) return Optional.empty();

    // the camera's focal length in pixels, from its field of view
    double focalLengthPixels =
        (TAG_CAM_SCREEN_WIDTH / 2.0)
            / Math.tan(Math.toRadians(TAG_CAM_HORIZONTAL_FOV_DEGREES / 2));

    // the tag is a known size, so how big it looks tells us how far away it is
    double distanceInches = TAG_SIZE_INCHES * focalLengthPixels / bestBlock.width;

    // angle up to the tag: the camera's tilt plus how far above the middle of the image it is.
    // screen y counts down from the top, so a smaller y is higher up
    int pixelsAboveCenter = (TAG_CAM_SCREEN_HEIGHT / 2) - bestBlock.y;
    double angleUpRadians =
        Math.toRadians(TAG_CAM_PITCH_DEGREES) + Math.atan(pixelsAboveCenter / focalLengthPixels);
    double tagHeightInches = TAG_CAM_HEIGHT_INCHES + distanceInches * Math.sin(angleUpRadians);

    boolean cellIsRaised = tagHeightInches > RAISED_CELL_MIN_HEIGHT_INCHES;
    // if we're looking at a lowered CELL, the CELL on the other end is the raised one
    boolean farCellIsRaised = bestIsFarCell == cellIsRaised;

    boolean farCellIsTowardsFlower =
        (robotSide == Robot.RobotSide.BLUE) == BLUE_FAR_CELL_IS_TOWARDS_FLOWER;
    Robot.HiveTippedUp direction =
        farCellIsRaised == farCellIsTowardsFlower
            ? Robot.HiveTippedUp.TOWARDS_FLOWER
            : Robot.HiveTippedUp.AWAY_FROM_FLOWER;

    telemetry.addData("hive tag", bestBlock.id + LEARNED_ID_TO_TAG_ID);
    telemetry.addData("hive tag width px", bestBlock.width);
    telemetry.addData("hive tag distance", distanceInches);
    telemetry.addData("hive tag height", tagHeightInches);
    telemetry.addData("hive tipped up", direction);
    return Optional.of(direction);
  }
}
