package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.ArrayList;
import java.util.List;

// a HuskyLens in tag recognition mode. it only gives a 2D box per tag, so distance comes from
// how wide the tag looks and height from how far up the image it is
public class HuskyLensTagCamera implements TagCamera {
  // the HuskyLens reports the order a tag was learned in, not its real AprilTag ID.
  // learn tags 30 to 45 in order so that learned ID 1 is tag 30, ID 2 is tag 31 and so on
  private static final int LEARNED_ID_TO_TAG_ID = 29;

  // TODO: measure these on the robot
  private static final double CAM_HEIGHT_INCHES = 12.5;
  private static final double CAM_PITCH_DEGREES = 30; // how far the camera tilts up
  private static final double CAM_HORIZONTAL_FOV_DEGREES = 50;
  private static final int CAM_SCREEN_WIDTH = 320;
  private static final int CAM_SCREEN_HEIGHT = 240;
  private static final double TAG_SIZE_INCHES = 3.25;

  // the camera's focal length in pixels, from its field of view
  private static final double FOCAL_LENGTH_PIXELS =
      (CAM_SCREEN_WIDTH / 2.0) / Math.tan(Math.toRadians(CAM_HORIZONTAL_FOV_DEGREES / 2));

  private final Vision.CachedBlocks blocks;

  public HuskyLensTagCamera(HardwareMap hardwareMap, String deviceName) {
    HuskyLens camera = hardwareMap.get(HuskyLens.class, deviceName);
    camera.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
    blocks = new Vision.CachedBlocks(camera);
  }

  public static int learnedIdToTagId(int learnedId) {
    return learnedId + LEARNED_ID_TO_TAG_ID;
  }

  @Override
  public List<Sighting> getTags(boolean fresh) {
    List<Sighting> sightings = new ArrayList<>();
    for (HuskyLens.Block block : blocks.get(fresh)) {
      // learned ID 0 means the camera sees a tag but was never taught it
      int tagId = block.id == 0 ? UNKNOWN_TAG : learnedIdToTagId(block.id);

      // the tag is a known size, so how big it looks tells us how far away it is
      double distanceInches = TAG_SIZE_INCHES * FOCAL_LENGTH_PIXELS / block.width;

      // angle up to the tag: the camera's tilt plus how far above the middle of the image it is.
      // screen y counts down from the top, so a smaller y is higher up
      int pixelsAboveCenter = (CAM_SCREEN_HEIGHT / 2) - block.y;
      double angleUpRadians =
          Math.toRadians(CAM_PITCH_DEGREES) + Math.atan(pixelsAboveCenter / FOCAL_LENGTH_PIXELS);
      double heightInches = CAM_HEIGHT_INCHES + distanceInches * Math.sin(angleUpRadians);

      sightings.add(new Sighting(tagId, distanceInches, heightInches));
    }
    return sightings;
  }

  @Override
  public String name() {
    return "HuskyLens";
  }
}
