package org.firstinspires.ftc.teamcode.Opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * Field centric mecanum drive + 3-motor intake + single flywheel, feed gated on flywheel speed.
 *
 * CONTROLLER MAP (Logitech F310 in XInput mode, switch on the back set to "X"; gamepad1)
 *   left stick          drive, field relative
 *   right stick X       turn
 *   BACK                reset IMU heading (point robot away from driver first)
 *   Y (tap)             toggle flywheel prespin (keeps wheel running between shots)
 *   right trigger       hold: shoot (spin up, feed only once at speed)
 *   right bumper        intake 1+2 IN
 *   A                   intake 1+2 OUT
 *   left bumper         intake 2+3 toward flywheel
 *   B                   intake 2+3 reverse
 *   left trigger        hold: reverse all intakes
 *   (manual intake buttons are ignored while shooting; priority is the order above)
 *
 * Hardware config names -- must match the Driver Station config exactly:
 *   Drive:    LeftFront, LeftBack, RightFront, RightBack, imu
 *   Intake:   Intake1, Intake2, Intake3
 *   Flywheel: PollenLauncher
 */
@TeleOp(name = "BioBuzz State TeleOp", group = "TeleOp")
public class BioBuzzStateTeleOp extends OpMode {

    private enum State { IDLE, SPINNING_UP, SHOOTING }

    private Drive drive;
    private Intake intake;
    private Flywheel flywheel;

    private State state = State.IDLE;
    private boolean prespin = false;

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
        if (gamepad1.back) {
            drive.resetHeading();
        }

        // turn negated: on the real robot stick-left was turning right
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, -gamepad1.right_stick_x);

        if (gamepad1.yWasPressed()) {
            prespin = !prespin;
        }

        if (gamepad1.right_trigger > 0.5) {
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

            if (gamepad1.right_bumper) {
                intake.intakeFront(1);
            } else if (gamepad1.a) {
                intake.intakeFront(-1);
            } else if (gamepad1.left_bumper) {
                intake.intakeBack(1);
            } else if (gamepad1.b) {
                intake.intakeBack(-1);
            } else if (gamepad1.left_trigger > 0.5) {
                intake.reverseAll();
            } else {
                intake.stop();
            }
        }

        telemetry.addData("State", state);
        telemetry.addData("Prespin", prespin);
        telemetry.addData("Flywheel RPM", "%.0f / %.0f", flywheel.getRpm(), Flywheel.TARGET_RPM);
        telemetry.addData("Heading (deg)", "%.1f", drive.getHeadingDegrees());
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        flywheel.stop();
    }
}
