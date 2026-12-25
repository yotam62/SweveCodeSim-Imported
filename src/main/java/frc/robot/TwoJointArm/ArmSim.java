package frc.robot.TwoJointArm;

import frc.robot.Constants;
import frc.robot.Constants.ArmConstants;
import frc.robot.TwoJointArm.KinematicsDynamics.JointAccelerations;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.util.Nat;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.numbers.N4;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.NumericalIntegration;


/*ok so the plan is this: In the big-ass function I take the current state's positions and speeds of the joints, 
and the forward dynamics (meaning if I plug x voltage what will the accel and speed and be, which I use the dynamics class and changes
based on mass matrix and shi like that). anyway I plug it all into the rk4 method that baysically calculates the accel and speed 
in 4 points instead of 1 and gives us a more detailed view of how the robot will act, and than the function spits out the 4 numbers:
 the new joint positions and speeds in the next point */
public class ArmSim implements ArmIO {

    public record SimState(double shoulderAngle, double elbowAngle, double shoulderVelocity, double elbowVelocity) {}

    
    private SimState currentState = new SimState(Constants.ArmConstants.shoulderStartingAngle, Constants.ArmConstants.elbowStartingAngle, 0, 0); // or whatever your real start angles are
    private double requestedShoulderVoltage = 0.0;
    private double requestedElbowVoltage = 0.0;
    private double appliedShoulderVoltage = 0.0;
    private double appliedElbowVoltage = 0.0;

    // Seconds spent above the regular current limit, and seconds back under it since
    private double shoulderBurstTimer = 0.0;
    private double shoulderRecoveryTimer = 0.0;
    private double elbowBurstTimer = 0.0;
    private double elbowRecoveryTimer = 0.0;



        public SimState getNextState(SimState previousState) {
            final int substeps = 10;
            final double subDt = 0.020 / substeps;

            SimState state = previousState;
            for (int i = 0; i < substeps; i++) {
                // The velocity changes every substep, so the voltage that fits the current limit does too
                appliedShoulderVoltage = limitVoltage(ArmConstants.shoulderMotor, requestedShoulderVoltage, state.shoulderVelocity(), shoulderBurstTimer);
                appliedElbowVoltage = limitVoltage(ArmConstants.elbowMotor, requestedElbowVoltage, state.elbowVelocity(), elbowBurstTimer);
                Matrix<N2, N1> u = VecBuilder.fill(appliedShoulderVoltage, appliedElbowVoltage);

                Matrix<N4, N1> x = VecBuilder.fill(
                    state.shoulderAngle(), state.elbowAngle(),
                    state.shoulderVelocity(), state.elbowVelocity());

                Matrix<N4, N1> next = NumericalIntegration.rk4(
            (Matrix<N4, N1> xIn, Matrix<N2, N1> uIn) -> {
                double shoulderAngle    = xIn.get(0, 0);
                double elbowAngle       = xIn.get(1, 0);
                double shoulderVelocity = xIn.get(2, 0);
                double elbowVelocity    = xIn.get(3, 0);

                double shoulderVoltage = uIn.get(0, 0);
                double elbowVoltage    = uIn.get(1, 0);

                double shoulderCurrent = ArmConstants.shoulderMotor.getCurrent(shoulderVelocity, shoulderVoltage);
                double elbowCurrent    = ArmConstants.elbowMotor.getCurrent(elbowVelocity, elbowVoltage);

                double shoulderTorque = ArmConstants.shoulderMotor.getTorque(shoulderCurrent);
                double elbowTorque    = ArmConstants.elbowMotor.getTorque(elbowCurrent);

                JointAccelerations accel = KinematicsDynamics.getAccelerations(
                    shoulderTorque, elbowTorque,
                    shoulderAngle, elbowAngle,
                    shoulderVelocity, elbowVelocity);

                return VecBuilder.fill(
                    shoulderVelocity, elbowVelocity,
                    accel.shoulderAcceleration(), accel.elbowAcceleration());
            }, x, u, subDt);

                state = new SimState(next.get(0,0), next.get(1,0), next.get(2,0), next.get(3,0));
            }
            return state;
        }
    

    @Override
    public void updateInputs(ArmIOinputs inputs) {
        updateBurstTimers();
        currentState = getNextState(currentState);
        inputs.elbowAngle = currentState.elbowAngle();
        inputs.elbowVelocity = currentState.elbowVelocity();
        inputs.shoulderAngle = currentState.shoulderAngle();
        inputs.shoulderVelocity = currentState.shoulderVelocity();
        inputs.elbowAppliedVoltage = appliedElbowVoltage;
        inputs.shoulderAppliedVoltage = appliedShoulderVoltage;
        inputs.shoulderAppliedAmps = getSupplyCurrent(ArmConstants.shoulderMotor, appliedShoulderVoltage, currentState.shoulderVelocity());
        inputs.elbowAppliedAmps = getSupplyCurrent(ArmConstants.elbowMotor, appliedElbowVoltage, currentState.elbowVelocity());

    }

    @Override
    public void setVoltage(double shoulderVoltage, double elbowVoltage) {
        requestedShoulderVoltage = Math.max(Math.min(12, shoulderVoltage), -12);
        requestedElbowVoltage = Math.max(Math.min(12, elbowVoltage), -12);
    }

    // Negative means the motor is sending current back to the battery
    private static double getSupplyCurrent(DCMotor motor, double volts, double velocity) {
        return motor.getCurrent(velocity, volts) * volts / motor.nominalVoltage;
    }

    // Returns the closest voltage to the requested one that stays within the current limit
    private static double limitVoltage(DCMotor motor, double volts, double velocity, double burstTimer) {
        // The small margin keeps rounding in the added-up times from ending the burst early
        double limit = burstTimer > ArmConstants.burstTime + 1e-6
            ? ArmConstants.regularSupplyCurrentLimit
            : ArmConstants.burstSupplyCurrentLimit;

        // supply current = volts * (volts - backEMF) / (R * nominalVoltage), solved for volts at the limit
        double backEMF = velocity / motor.Kv;
        double root = Math.sqrt(backEMF * backEMF + 4 * motor.nominalVoltage * motor.R * limit);
        return Math.max((backEMF - root) / 2, Math.min((backEMF + root) / 2, volts));
    }

    // Uses the requested voltage, so a joint only recovers once it stops asking for high current
    private void updateBurstTimers() {
        if (getSupplyCurrent(ArmConstants.shoulderMotor, requestedShoulderVoltage, currentState.shoulderVelocity())
                > ArmConstants.regularSupplyCurrentLimit) {
            shoulderBurstTimer += ArmConstants.dt;
            shoulderRecoveryTimer = 0;
        } else {
            shoulderRecoveryTimer += ArmConstants.dt;
            if (shoulderRecoveryTimer >= ArmConstants.burstRecoveryTime) shoulderBurstTimer = 0;
        }

        if (getSupplyCurrent(ArmConstants.elbowMotor, requestedElbowVoltage, currentState.elbowVelocity())
                > ArmConstants.regularSupplyCurrentLimit) {
            elbowBurstTimer += ArmConstants.dt;
            elbowRecoveryTimer = 0;
        } else {
            elbowRecoveryTimer += ArmConstants.dt;
            if (elbowRecoveryTimer >= ArmConstants.burstRecoveryTime) elbowBurstTimer = 0;
        }
    }

}
