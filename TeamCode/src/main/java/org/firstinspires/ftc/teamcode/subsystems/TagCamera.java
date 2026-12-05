package org.firstinspires.ftc.teamcode.subsystems;

import java.util.List;

// a camera that finds AprilTags and works out how high above the tiles each one is.
// Vision only needs the tag's ID and height to tell which way a HIVE is tipped, so any camera
// that can give those works
public interface TagCamera {
  // tagId when the camera sees a tag but can't say which one (a HuskyLens tag it wasn't taught)
  int UNKNOWN_TAG = -1;

  class Sighting {
    public final int tagId; // the real AprilTag ID, or UNKNOWN_TAG
    public final double distanceInches; // straight line from the camera lens to the tag
    public final double heightInches; // tag center above the tiles

    public Sighting(int tagId, double distanceInches, double heightInches) {
      this.tagId = tagId;
      this.distanceInches = distanceInches;
      this.heightInches = heightInches;
    }

    @Override
    public String toString() {
      return String.format("%.1f in away, %.1f in up", distanceInches, heightInches);
    }
  }

  // every tag in the latest frame. fresh: don't hand back a cached result, read the camera now
  List<Sighting> getTags(boolean fresh);

  // a short name for telemetry
  String name();
}
