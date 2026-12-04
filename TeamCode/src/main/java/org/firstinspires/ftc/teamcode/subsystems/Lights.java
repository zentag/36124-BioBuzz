package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

public class Lights {
    private final GoBildaPrismDriver prism;
    private final PrismAnimations.Rainbow rainbow = new PrismAnimations.Rainbow();
    private final PrismAnimations.Solid solid = new PrismAnimations.Solid(Color.BLUE);
    // endgame: flashes between the normal color and yellow, 300 ms each, so the drivers still
    // see full / shooting while knowing time is almost up
    private final PrismAnimations.Blink endgame = new PrismAnimations.Blink(Color.BLUE, Color.YELLOW, 600, 300);
    private final PrismAnimations.Snakes matchOver = new PrismAnimations.Snakes(Color.RED, Color.ORANGE, Color.YELLOW);
    private Color showing = Color.BLUE;
    private boolean started = false;
    private boolean inEndgame = false;
    private boolean ended = false;

    // rainbow while the robot sits in init
    public Lights(HardwareMap hardwareMap) {
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, rainbow);
    }

    // swaps the rainbow for solid blue. call from the OpMode's start()
    public void start() {
        solid.setPrimaryColor(Color.BLUE);
        showing = Color.BLUE;
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, solid);
        started = true;
    }

    // red, orange and yellow snakes once the match is over. call from teleop's stop().
    // the Prism keeps running it after the OpMode ends, until the next OpMode's init
    public void end() {
        ended = true;
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, matchOver);
    }

    // green while shooting, red when full, blue otherwise. shooting wins, since the robot is
    // usually full when it starts shooting. in endgame that color flashes with yellow
    public void update(boolean full, boolean shooting, boolean endgameStarted) {
        // keep the rainbow until start(), and the end animation once the match is over
        if (!started || ended) return;

        Color color = Color.BLUE;
        if (full) color = Color.RED;
        if (shooting) color = Color.GREEN;

        // switch from the solid color to the flashing one once, when endgame starts
        if (endgameStarted && !inEndgame) {
            inEndgame = true;
            endgame.setPrimaryColor(color);
            showing = color;
            prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, endgame);
            return;
        }

        // only send the color to the Prism when it changes, so it doesn't flicker
        if (color != showing) {
            if (inEndgame) {
                endgame.setPrimaryColor(color);
            } else {
                solid.setPrimaryColor(color);
            }
            prism.updateAnimationFromIndex(GoBildaPrismDriver.LayerHeight.LAYER_0);
            showing = color;
        }
    }
}
