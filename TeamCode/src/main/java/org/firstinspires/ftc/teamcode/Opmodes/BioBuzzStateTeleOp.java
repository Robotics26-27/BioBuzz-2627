package org.firstinspires.ftc.teamcode.Opmodes;

import com.bylazar.gamepad.PanelsGamepad;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * Field centric mecanum drive + 3-motor intake + single flywheel, feed gated on flywheel speed.
 *
 * CONTROLLER MAP (gamepad1 on Driver Hub, or a gamepad plugged into the computer via Panels)
 *   left stick          drive, field relative
 *   right stick X       turn
 *   X or BACK           reset IMU heading (point robot away from driver first)
 *   Y (tap)             toggle flywheel prespin (keeps wheel running between shots)
 *   D-pad up / down     flywheel target RPM +100 / -100 (default 4250)
 *   right trigger       hold: shoot (spin up, feed only once at speed)
 *   right bumper        intake 1+2 IN
 *   A                   intake 1+2 OUT
 *   left bumper         intake 2+3 toward flywheel
 *   B                   intake 2+3 reverse
 *   left trigger        hold: reverse all intakes
 *   (manual intake buttons are ignored while shooting; priority is the order above)
 *
 * Hardware config names -- must match the Driver Station config exactly:
 *   Control Hub:   RightBack (0), RightFront (1), LeftFront (2), LeftBack (3), imu (I2C bus 0)
 *   Expansion Hub: Intake1 (0), Intake2 (1), Intake3 (2), PollenLauncher (3)
 */
@TeleOp(name = "BioBuzz State TeleOp", group = "TeleOp")
public class BioBuzzStateTeleOp extends OpMode {

    private enum State { IDLE, SPINNING_UP, SHOOTING }

    private Drive drive;
    private Intake intake;
    private Flywheel flywheel;

    private State state = State.IDLE;
    private boolean prespin = false;
    private boolean lastY = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void init() {
        drive = new Drive(hardwareMap);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);

        telemetry.addLine("Point robot away from driver, then press start.");
    }

    @Override
    public void start() {
        drive.resetHeading();
    }

    @Override
    public void loop() {
        // Driver Hub gamepad1 merged with the Panels browser gamepad, so either can drive.
        Gamepad g1 = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);

        if (g1.back || g1.x) {
            drive.resetHeading();
        }

        // turn not negated: with current wheel directions, negating made stick-left turn right
        drive.drive(-g1.left_stick_y, g1.left_stick_x, g1.right_stick_x);

        // Manual edge detect: asCombinedFTCGamepad returns a new Gamepad each call, so yWasPressed() can't track.
        if (g1.y && !lastY) {
            prespin = !prespin;
        }
        lastY = g1.y;

        if (g1.dpad_up && !lastDpadUp) {
            flywheel.targetRpm += 100;
        }
        if (g1.dpad_down && !lastDpadDown) {
            flywheel.targetRpm -= 100;
        }
        lastDpadUp = g1.dpad_up;
        lastDpadDown = g1.dpad_down;

        if (g1.right_trigger > 0.5) {
            flywheel.spinUp();
            // shortcut: feed latches once at speed; if shots get inconsistent, drop back to SPINNING_UP when !isAtSpeed()
            if (state != State.SHOOTING) {
                state = flywheel.isAtSpeed() ? State.SHOOTING : State.SPINNING_UP;
            }
            if (state == State.SHOOTING) {
                intake.shoot();
            } else {
                intake.stop(); // never feed into a slow wheel
            }
        } else {
            state = State.IDLE;
            if (prespin) {
                flywheel.spinUp();
            } else {
                flywheel.stop();
            }

            if (g1.right_bumper) {
                intake.intakeFront(1);
            } else if (g1.a) {
                intake.intakeFront(-1);
            } else if (g1.left_bumper) {
                intake.intakeBack(1);
            } else if (g1.b) {
                intake.intakeBack(-1);
            } else if (g1.left_trigger > 0.5) {
                intake.reverseAll();
            } else {
                intake.stop();
            }
        }

        telemetry.addData("State", state);
        telemetry.addData("Prespin", prespin);
        telemetry.addData("Target RPM (dpad up/down)", "%.0f", flywheel.targetRpm);
        telemetry.addData("Flywheel RPM", "%.0f / %.0f", flywheel.getRpm(), flywheel.targetRpm);
        telemetry.addData("Heading (deg)", "%.1f", drive.getHeadingDegrees());
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        flywheel.stop();
    }
}
