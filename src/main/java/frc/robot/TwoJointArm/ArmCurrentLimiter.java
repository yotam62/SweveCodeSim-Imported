package frc.robot.TwoJointArm;

import frc.robot.Constants.ArmConstants;
import org.wpilib.math.system.DCMotor;

/**
 * Limits the supply current of one joint's motor. Short bursts up to the burst limit are allowed, and
 * after burstTime the limit drops to the regular one until the demand has stayed low for burstRecoveryTime.
 */
public class ArmCurrentLimiter {

    // Keeps the burst from running one loop long because of rounding in the added-up times
    private static final double timeTolerance = 1e-6;

    private final DCMotor motor;
    private double burstTimer = 0;
    private double recoveryTimer = 0;

    /** @param motor the joint's motor, with its gear reduction already applied */
    public ArmCurrentLimiter(DCMotor motor) {
        this.motor = motor;
    }

    /** Updates the burst timers. Call once per loop, with the voltage requested before limiting. */
    public void update(double requestedVolts, double velocity, double dt) {
        if (getSupplyCurrent(requestedVolts, velocity) > ArmConstants.regularSupplyCurrentLimit) {
            burstTimer += dt;
            recoveryTimer = 0;
        } else {
            recoveryTimer += dt;
            if (recoveryTimer >= ArmConstants.burstRecoveryTime - timeTolerance) {
                burstTimer = 0;
            }
        }
    }

    /** The supply current limit that applies right now, in amps. */
    public double getActiveLimit() {
        return burstTimer > ArmConstants.burstTime + timeTolerance
            ? ArmConstants.regularSupplyCurrentLimit
            : ArmConstants.burstSupplyCurrentLimit;
    }

    /** Returns the closest voltage to the requested one that stays within the active limit. */
    public double limitVoltage(double requestedVolts, double velocity) {
        // supply current = volts * (volts - backEMF) / (R * nominalVoltage), solved for volts at the limit
        double backEMF = velocity / motor.Kv;
        double root = Math.sqrt(backEMF * backEMF + 4 * motor.nominalVoltage * motor.R * getActiveLimit());
        double minVolts = (backEMF - root) / 2;
        double maxVolts = (backEMF + root) / 2;
        return Math.max(minVolts, Math.min(maxVolts, requestedVolts));
    }

    /** Supply current in amps. Negative means the motor is sending current back to the battery. */
    public double getSupplyCurrent(double volts, double velocity) {
        return motor.getCurrent(velocity, volts) * volts / motor.nominalVoltage;
    }
}
