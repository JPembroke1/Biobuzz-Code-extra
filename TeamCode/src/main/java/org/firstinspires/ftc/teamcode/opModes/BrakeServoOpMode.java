package org.firstinspires.ftc.teamcode.opModes;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Brake servo tuner (1 Dec 2026). Sets and tests the released / engaged positions of the
 * two brake servos, separately or together.
 *
 * GAMEPAD 1
 *   D-pad up      all selected servos -> RELEASED position
 *   D-pad down    all selected servos -> ENGAGED position
 *   D-pad left    select LEFT servo         (press again with D-pad right for BOTH)
 *   D-pad right   select RIGHT servo
 *   X             select BOTH servos
 *   Right bumper  jog selected servo(s) +jogStep   (manual mode)
 *   Left bumper   jog selected servo(s) -jogStep
 *   Right trigger hold = fine jog (fineJogStep instead of jogStep)
 *   Y             save the current position as RELEASED for the selected servo(s)
 *   A             save the current position as ENGAGED for the selected servo(s)
 *
 * Saved values only last until the OpMode stops: copy the numbers from telemetry into the
 * settings below (or into RobotSettings). The settings can also be edited live in Panels:
 * while a servo is in RELEASED or ENGAGED mode it follows the setting as you change it.
 *
 * Servo names must match the robot configuration: brakeServoLeft, brakeServoRight.
 */
@Configurable
@TeleOp(name = "1. Brake Test", group = "Main")
public class BrakeServoOpMode extends OpMode {

    public static String leftServoName = "brakeServoLeft";
    public static String rightServoName = "brakeServoRight";

    public static double leftReleasedPosition = 0.0;
    public static double leftEngagedPosition = 0.1;
    public static double rightReleasedPosition = 0.0;
    public static double rightEngagedPosition = 0.1;

    public static double jogStep = 0.01;
    public static double fineJogStep = 0.002;

    /** true = the servos move to RELEASED during INIT. false = they stay still until start. */
    public static boolean moveOnInit = true;

    private enum Mode { RELEASED, ENGAGED, MANUAL }
    private enum Selection { LEFT, RIGHT, BOTH }

    /** One brake servo and its state. */
    private static class Brake {
        final String label;
        final Servo servo;   // null if not found in the configuration
        Mode mode = Mode.RELEASED;
        double manualPosition = 0.0;
        double lastCommanded = Double.NaN;

        Brake(String label, Servo servo) {
            this.label = label;
            this.servo = servo;
        }
    }

    private Brake left;
    private Brake right;
    private Selection selection = Selection.BOTH;
    private String lastAction = "none";

    private boolean prevUp, prevDown, prevLeft, prevRight, prevX, prevY, prevA, prevRb, prevLb;

    @Override
    public void init() {
        left = new Brake("LEFT", findServo(leftServoName));
        right = new Brake("RIGHT", findServo(rightServoName));
        if (moveOnInit) {
            apply(left);
            apply(right);
        }
    }

    @Override
    public void init_loop() {
        showTelemetry();
    }

    @Override
    public void start() {
        apply(left);
        apply(right);
    }

    @Override
    public void loop() {
        boolean fine = gamepad1.right_trigger > 0.5;
        double step = Math.abs(fine ? fineJogStep : jogStep);

        if (pressed(gamepad1.dpad_left, prevLeft)) {
            selection = selection == Selection.RIGHT ? Selection.BOTH : Selection.LEFT;
        }
        if (pressed(gamepad1.dpad_right, prevRight)) {
            selection = selection == Selection.LEFT ? Selection.BOTH : Selection.RIGHT;
        }
        if (pressed(gamepad1.x, prevX)) selection = Selection.BOTH;

        if (pressed(gamepad1.dpad_up, prevUp)) {
            forSelected(b -> b.mode = Mode.RELEASED);
            lastAction = selectionName() + " -> RELEASED";
        }
        if (pressed(gamepad1.dpad_down, prevDown)) {
            forSelected(b -> b.mode = Mode.ENGAGED);
            lastAction = selectionName() + " -> ENGAGED";
        }
        if (pressed(gamepad1.right_bumper, prevRb)) jogSelected(step);
        if (pressed(gamepad1.left_bumper, prevLb)) jogSelected(-step);

        if (pressed(gamepad1.y, prevY)) {
            forSelected(b -> savePosition(b, true));
            lastAction = selectionName() + " saved as RELEASED";
        }
        if (pressed(gamepad1.a, prevA)) {
            forSelected(b -> savePosition(b, false));
            lastAction = selectionName() + " saved as ENGAGED";
        }

        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevLeft = gamepad1.dpad_left;
        prevRight = gamepad1.dpad_right;
        prevX = gamepad1.x;
        prevY = gamepad1.y;
        prevA = gamepad1.a;
        prevRb = gamepad1.right_bumper;
        prevLb = gamepad1.left_bumper;

        // Every loop, so live Panels edits of the positions take effect straight away
        apply(left);
        apply(right);
        showTelemetry();
    }

    // ---------------------------------------------------------------------------------------

    private Servo findServo(String name) {
        try {
            return hardwareMap.get(Servo.class, name);
        } catch (RuntimeException e) {
            return null;
        }
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private interface BrakeAction { void run(Brake b); }

    private void forSelected(BrakeAction action) {
        if (selection != Selection.RIGHT) action.run(left);
        if (selection != Selection.LEFT) action.run(right);
    }

    private String selectionName() {
        return selection.name();
    }

    /** Switches the selected servo(s) to manual, starting from where they are now. */
    private void jogSelected(double delta) {
        forSelected(b -> {
            if (b.mode != Mode.MANUAL) b.manualPosition = targetPosition(b);
            b.mode = Mode.MANUAL;
            b.manualPosition = clamp(b.manualPosition + delta);
        });
        lastAction = String.format("%s jog %+.3f", selectionName(), delta);
    }

    /** Stores the servo's current position as its released or engaged setting. */
    private void savePosition(Brake b, boolean released) {
        double pos = targetPosition(b);
        if (b == left) {
            if (released) leftReleasedPosition = pos; else leftEngagedPosition = pos;
        } else {
            if (released) rightReleasedPosition = pos; else rightEngagedPosition = pos;
        }
        b.mode = released ? Mode.RELEASED : Mode.ENGAGED;
    }

    private double targetPosition(Brake b) {
        switch (b.mode) {
            case ENGAGED:
                return clamp(b == left ? leftEngagedPosition : rightEngagedPosition);
            case MANUAL:
                return clamp(b.manualPosition);
            case RELEASED:
            default:
                return clamp(b == left ? leftReleasedPosition : rightReleasedPosition);
        }
    }

    /** Only writes to the servo when the position changes. */
    private void apply(Brake b) {
        if (b.servo == null) return;
        double pos = targetPosition(b);
        if (Double.compare(pos, b.lastCommanded) != 0) {
            b.servo.setPosition(pos);
            b.lastCommanded = pos;
        }
    }

    private static double clamp(double v) {
        if (!Double.isFinite(v)) return 0.0;
        return Math.max(0.0, Math.min(1.0, v));
    }

    private void showTelemetry() {
        telemetry.addLine("===== BRAKE SERVO TUNER =====");
        telemetry.addData("Selected", "%s  (D-pad L/R, X = both)", selectionName());
        brakeLine(left, leftReleasedPosition, leftEngagedPosition);
        brakeLine(right, rightReleasedPosition, rightEngagedPosition);
        telemetry.addData("Jog Step", "%.3f  (hold RT: %.3f)", jogStep, fineJogStep);
        telemetry.addData("Last", lastAction);
        telemetry.addLine("D-pad up = released, down = engaged, bumpers = jog");
        telemetry.addLine("Y = save as released, A = save as engaged");
        telemetry.update();
    }

    private void brakeLine(Brake b, double released, double engaged) {
        if (b.servo == null) {
            telemetry.addData(b.label, "NOT FOUND - check the config name");
            return;
        }
        telemetry.addData(b.label, "%s at %.3f | released %.3f, engaged %.3f",
                b.mode, targetPosition(b), released, engaged);
    }
}