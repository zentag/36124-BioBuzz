package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.RectF;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;

public class Field {
    public static final float FIELD_SIZE = 141.5F;
    public static final float TILE = 24;
    public static final float EDGE_TILE = 22.75F;
    public static final float FLOWER_SIZE = 6;
    public static final float ROBOT_DIAGONAL = 26;
    public static final float OBSTACLE_CLEARANCE = ROBOT_DIAGONAL / 2;
    // smaller clearance for the start and end of a path, where the robot is at a spot we chose on
    // purpose and is usually squared up to it, so its corners don't stick out as far
    public static final float NEAR_END_CLEARANCE = 8;
    // how far from each end of a path, in inches, the smaller clearance and no wall check apply
    public static final double NEAR_END_DISTANCE = 16;

    public Pose[] safePoints;
    public RectF[] obstacles;
    public RectF[] nearEndObstacles;

    private static RectF square(float centerX, float centerY, float size) {
        float half = size / 2;
        return new RectF(centerX - half, centerY - half, centerX + half, centerY + half);
    }

    public Field(Robot.RobotSide robotSide) {
        PoseFactory p = PoseFactory.degrees();

        if (robotSide == Robot.RobotSide.RED) {
            double center = FIELD_SIZE / 2;
            p = p.mirrorAroundPoint(center, center);
        }

        safePoints = new Pose[]{
                p.of(82, 22, 0),
                p.of(120, 124, 0),
                p.of(115, 33, 0)
        };


        // flower 1 is against the left wall (x = 0), centered two tiles up.
        // each next flower is the one before it rotated 90 degrees around the field center,
        // which puts them against the bottom, right and top walls.
        // this layout is the same after a 180 degree turn, so red and blue don't need different values
        float wallOffset = FLOWER_SIZE / 2;   // flower center is half a flower away from its wall
        float twoTiles = EDGE_TILE + TILE;    // the seam two tiles from the wall: 46.75

        RectF[] actualObstacles = new RectF[]{
                // middle of the field (RectF wants left, top, right, bottom with top < bottom)
                new RectF(42.75F, 51.25F, 98.75F, 90.25F),

                // flowers
                square(wallOffset, twoTiles, FLOWER_SIZE),                           // left wall
                square(FIELD_SIZE - twoTiles, wallOffset, FLOWER_SIZE),              // bottom wall
                square(FIELD_SIZE - wallOffset, FIELD_SIZE - twoTiles, FLOWER_SIZE), // right wall
                square(twoTiles, FIELD_SIZE - wallOffset, FLOWER_SIZE),              // top wall
        };

        // grow every obstacle so the robot's corners can't clip it (a negative inset grows the rectangle)
        obstacles = grow(actualObstacles, OBSTACLE_CLEARANCE);
        nearEndObstacles = grow(actualObstacles, NEAR_END_CLEARANCE);
    }

    // copies of the rectangles, each grown by the clearance on every side
    private static RectF[] grow(RectF[] rectangles, float clearance) {
        RectF[] grown = new RectF[rectangles.length];
        for (int i = 0; i < rectangles.length; i++) {
            grown[i] = new RectF(rectangles[i]);
            grown[i].inset(-clearance, -clearance);
        }
        return grown;
    }

    public boolean isPathClear(Path path) {
        // the area the robot's center can be in without its corners hitting a wall
        RectF fullUsableField = new RectF(0, 0, FIELD_SIZE, FIELD_SIZE);
        fullUsableField.inset(OBSTACLE_CLEARANCE, OBSTACLE_CLEARANCE);

        int samples = 50;
        Pose[] poses = new Pose[samples + 1];
        for (int i = 0; i <= samples; i++) {
            poses[i] = path.get(i / (double) samples);
        }

        // how far along the path each sample is, in inches, so "near the ends" is a fixed distance
        // instead of a fraction of the path. a fraction made short paths into the shooting spot
        // check its tight middle against the big obstacles, which blocked every way in
        double[] distanceAlong = new double[samples + 1];
        for (int i = 1; i <= samples; i++) {
            distanceAlong[i] = distanceAlong[i - 1] + poses[i].distance(poses[i - 1]);
        }
        double pathLength = distanceAlong[samples];

        for (int i = 0; i <= samples; i++) {
            float x = (float) poses[i].x();
            float y = (float) poses[i].y();

            // the start and end are known good spots (like the shooting position against the wall,
            // right next to a flower), so near them skip the walls and use the tighter obstacles
            boolean nearEnds = distanceAlong[i] < NEAR_END_DISTANCE
                    || pathLength - distanceAlong[i] < NEAR_END_DISTANCE;
            if (!nearEnds && !fullUsableField.contains(x, y)) return false;

            for (RectF r : nearEnds ? nearEndObstacles : obstacles) {
                if (r.contains(x, y)) return false;
            }
        }
        return true;
    }
}
