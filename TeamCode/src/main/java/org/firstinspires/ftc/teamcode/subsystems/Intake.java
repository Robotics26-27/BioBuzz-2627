package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Three-motor intake.
 * Hardware names: "Intake1", "Intake2", "Intake3".
 * Intake 1+2 pull balls into the holding area. Intake 2+3 push them into the flywheel.
 */
public class Intake {

    // Placeholders, tune on robot
    public static final double INTAKE_POWER = 0.4;   // intake 1+2 when collecting
    public static final double TRANSFER_POWER = 0.8; // intake 2+3 when moving balls toward flywheel manually
    public static final double SHOOT_POWER_12 = 0.9; // intake 1 and 2 while shooting
    public static final double SHOOT_POWER_3 = 1.0;  // intake 3 while shooting, fastest

    private final DcMotor intake1, intake2, intake3;

    public Intake(HardwareMap hardwareMap) {
        intake1 = hardwareMap.get(DcMotor.class, "Intake1");
        intake2 = hardwareMap.get(DcMotor.class, "Intake2");
        intake3 = hardwareMap.get(DcMotor.class, "Intake3");

        // ===== MOTOR DIRECTIONS: CHANGE HERE =====
        // Positive power must move balls toward the flywheel. All FORWARD are placeholders. Flip any that don't.
        intake1.setDirection(DcMotor.Direction.FORWARD);
        intake2.setDirection(DcMotor.Direction.FORWARD);
        intake3.setDirection(DcMotor.Direction.FORWARD);
        // =========================================

        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPowers(double p1, double p2, double p3) {
        intake1.setPower(p1);
        intake2.setPower(p2);
        intake3.setPower(p3);
    }

    public void intakeFront(double direction) {
        setPowers(direction * INTAKE_POWER, direction * INTAKE_POWER, 0);
    }

    public void intakeBack(double direction) {
        setPowers(0, direction * TRANSFER_POWER, direction * TRANSFER_POWER);
    }

    public void shoot() {
        setPowers(SHOOT_POWER_12, SHOOT_POWER_12, SHOOT_POWER_3);
    }

    public void reverseAll() {
        setPowers(-INTAKE_POWER, -INTAKE_POWER, -INTAKE_POWER);
    }

    public void stop() {
        setPowers(0, 0, 0);
    }
}
