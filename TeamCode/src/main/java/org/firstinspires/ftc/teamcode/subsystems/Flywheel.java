package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Velocity-controlled launcher flywheel ("PollenLauncher" motor).
 * Holds targetRpm with velocity PIDF so repeated shots do not drop the wheel speed.
 */
public class Flywheel {

    // TUNE ON ROBOT: placeholders, not measured values.
    /** Encoder counts per output revolution. 28 is a bare goBILDA/REV motor (no gearbox). */
    public static final double TICKS_PER_REV = 28.0;
    /** Default 3850 (tested sweet spot); TeleOp D-pad adjusts it live. */
    public double targetRpm = 3850.0;
    /** How close to target counts as ready to fire. */
    public static final double RPM_TOLERANCE = 60.0;

    // TUNE ON ROBOT: same placeholders as FlywheelShooter. F carries the load, P trims it.
    private static final double VELOCITY_P = 1.5;
    private static final double VELOCITY_I = 0.1;
    private static final double VELOCITY_D = 0.0;
    private static final double VELOCITY_F = 13.0;

    private final DcMotorEx motor;
    private boolean spinning = false;

    public Flywheel(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "PollenLauncher");

        // ===== MOTOR DIRECTION: CHANGE HERE =====
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        // ===== MOTOR DIRECTION: CHANGE HERE =====

        // FLOAT: braking a spun-up flywheel wrecks the gearbox, so let it coast.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocityPIDFCoefficients(VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F);
    }

    /** Spin up to targetRpm. Call stop() to let it coast down. */
    public void spinUp() {
        motor.setVelocity(rpmToTicksPerSecond(targetRpm));
        spinning = true;
    }

    /** Command zero velocity; wheel coasts (FLOAT), no active braking. */
    public void stop() {
        motor.setVelocity(0.0);
        spinning = false;
    }

    public boolean isSpinning() {
        return spinning;
    }

    /** Measured wheel speed in RPM. */
    public double getRpm() {
        return ticksPerSecondToRpm(motor.getVelocity());
    }

    /** True when commanded to spin and measured speed is within RPM_TOLERANCE of targetRpm. */
    public boolean isAtSpeed() {
        return spinning && Math.abs(getRpm() - targetRpm) < RPM_TOLERANCE;
    }

    private static double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    private static double ticksPerSecondToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / TICKS_PER_REV;
    }
}
