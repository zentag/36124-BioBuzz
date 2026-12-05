package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

// a Limelight 3A running an AprilTag pipeline. it solves each tag's full 3D position relative to
// the lens, so unlike the HuskyLens there's no guessing distance from the tag's size in pixels.
//
// set up in the Limelight web UI: an AprilTag (fiducial) pipeline in slot PIPELINE, family 36h11,
// tag size 82.55 mm (3.25 in). the 3D pose is only right if the tag size is right
public class LimelightTagCamera implements TagCamera {
  private static final int PIPELINE = 0;

  // TODO: measure these on the robot
  private static final double CAM_HEIGHT_INCHES = 12.5; // lens above the tiles
  private static final double CAM_PITCH_DEGREES = 30; // how far the camera tilts up

  // the Limelight is polled in the background, so getLatestResult() is cheap and always the
  // newest frame it has. a result older than this means the camera stopped sending, so ignore it
  private static final long MAX_STALENESS_MS = 200;
  private static final int POLL_RATE_HZ = 100;

  private final Limelight3A limelight;

  public LimelightTagCamera(HardwareMap hardwareMap, String deviceName) {
    limelight = hardwareMap.get(Limelight3A.class, deviceName);
    limelight.setPollRateHz(POLL_RATE_HZ);
    limelight.pipelineSwitch(PIPELINE);
    limelight.start();
  }

  // fresh is ignored: there's no cache here, every call already gets the newest frame. the
  // Limelight makes frames much faster than Vision's confirm reads are spaced, so those still
  // each see a new one
  @Override
  public List<Sighting> getTags(boolean fresh) {
    List<Sighting> sightings = new ArrayList<>();
    LLResult result = limelight.getLatestResult();
    if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
      return sightings;
    }

    double pitchRadians = Math.toRadians(CAM_PITCH_DEGREES);
    for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
      // camera space: x to the right, y down, z straight out of the lens
      Position tag = fiducial.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
      double distanceInches = Math.sqrt(tag.x * tag.x + tag.y * tag.y + tag.z * tag.z);

      // tilt the camera's axes back up to level: how far up the tag is from the lens is its
      // forward distance times sin(pitch) plus its "up" (-y) distance times cos(pitch)
      double heightInches =
          CAM_HEIGHT_INCHES + tag.z * Math.sin(pitchRadians) - tag.y * Math.cos(pitchRadians);

      sightings.add(new Sighting(fiducial.getFiducialId(), distanceInches, heightInches));
    }
    return sightings;
  }

  @Override
  public String name() {
    return "Limelight 3A";
  }
}
