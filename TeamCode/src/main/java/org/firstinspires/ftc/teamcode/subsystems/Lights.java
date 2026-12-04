package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

public class Lights {
    private final GoBildaPrismDriver prism;
    private final PrismAnimations.Rainbow rainbow = new PrismAnimations.Rainbow();
    private final PrismAnimations.Solid solid = new PrismAnimations.Solid(Color.BLUE);
    // yellow from the Ramp Robotics logo, used for the endgame flash
    private static final Color LOGO_YELLOW = new Color(255, 192, 31);

    // match over: the same built-in rainbow as init, which shows correct colors on our strip,
    // limited to the logo's red-orange-yellow part of the color wheel (red is 0, yellow is 60).
    // custom color lists (Snakes) kept coming out washed out, so this avoids them
    public static final float MATCH_OVER_START_HUE = 0;
    // stops short of true yellow (60): the strip's bright green LEDs make high hues look green,
    // and a narrower range spends more of the strip on red and orange
    public static final float MATCH_OVER_STOP_HUE = 18;
    public static final int MATCH_OVER_BRIGHTNESS = 50;

    // endgame: flashes between the normal color and yellow, 300 ms each, so the drivers still
    // see full / shooting while knowing time is almost up
    private final PrismAnimations.Blink endgame = new PrismAnimations.Blink(Color.BLUE, LOGO_YELLOW, 600, 300);
    private final PrismAnimations.Rainbow matchOver = new PrismAnimations.Rainbow(MATCH_OVER_START_HUE, MATCH_OVER_STOP_HUE);
    private Color showing = Color.BLUE;
    private boolean started = false;
    private boolean inEndgame = false;
    private boolean ended = false;

    // rainbow while the robot sits in init
    public Lights(HardwareMap hardwareMap) {
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        show(rainbow);

        // 0 to 100
        matchOver.setBrightness(MATCH_OVER_BRIGHTNESS);
    }

    // the Prism keeps running whatever it had on its other layers (like its boot animation),
    // drawn over ours and mixed into our colors. clear them all before showing a new animation
    private void show(PrismAnimations.AnimationBase animation) {
        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, animation);
    }

    // swaps the rainbow for solid blue. call from the OpMode's start()
    public void start() {
        solid.setPrimaryColor(Color.BLUE);
        showing = Color.BLUE;
        show(solid);
        started = true;
    }

    // red, orange and yellow snakes once the match is over. call from teleop's stop().
    // the Prism keeps running it after the OpMode ends, until the next OpMode's init
    public void end() {
        ended = true;
        show(matchOver);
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
            show(endgame);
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
