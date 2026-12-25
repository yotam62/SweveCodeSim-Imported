package frc.robot.TwoJointArm;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.Constants.ArmConstants;
import frc.robot.TwoJointArm.KinematicsDynamics.JointVoltages;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;

class ArmCurrentLimiterTest {

    private static final double dt = ArmConstants.dt;
    private static final double burst = ArmConstants.burstSupplyCurrentLimit;
    private static final double regular = ArmConstants.regularSupplyCurrentLimit;

    private final ArmCurrentLimiter limiter = new ArmCurrentLimiter(ArmConstants.shoulderMotor);

    private void run(double volts, double seconds) {
        for (int i = 0; i < Math.round(seconds / dt); i++) {
            limiter.update(volts, 0, dt);
        }
    }

    @Test
    void neverExceedsBurstLimit() {
        for (double velocity = -10; velocity <= 10; velocity += 0.5) {
            for (double volts = -12; volts <= 12; volts += 0.5) {
                double limited = limiter.limitVoltage(volts, velocity);
                assertTrue(limiter.getSupplyCurrent(limited, velocity) <= burst + 1e-6);
            }
        }
    }

    @Test
    void limitsBothDirectionsAndLeavesSmallVoltagesAlone() {
        assertEquals(burst, limiter.getSupplyCurrent(limiter.limitVoltage(12, 0), 0), 1e-6);
        assertEquals(burst, limiter.getSupplyCurrent(limiter.limitVoltage(-12, 0), 0), 1e-6);
        assertTrue(limiter.limitVoltage(-12, 0) < 0);
        assertEquals(1, limiter.limitVoltage(1, 0), 1e-9);
    }

    @Test
    void dropsToRegularLimitAfterBurstTime() {
        run(12, ArmConstants.burstTime);
        assertEquals(burst, limiter.getActiveLimit());
        run(12, dt);
        assertEquals(regular, limiter.getActiveLimit());
        assertEquals(regular, limiter.getSupplyCurrent(limiter.limitVoltage(12, 0), 0), 1e-6);
    }

    @Test
    void onlyFullRecoveryAllowsAnotherBurst() {
        run(12, ArmConstants.burstTime + dt);
        run(0, ArmConstants.burstRecoveryTime / 2);
        run(12, dt);
        assertEquals(regular, limiter.getActiveLimit());
        run(0, ArmConstants.burstRecoveryTime);
        assertEquals(burst, limiter.getActiveLimit());
    }

    /** Runs one loop the way the arm commands do. */
    private static void step(ArmSim sim, KinematicsDynamics kinematics, ArmIO.ArmIOinputs inputs, ArmPointTraj target) {
        ArmPointTraj current = new ArmPointTraj(
            inputs.shoulderAngle, inputs.elbowAngle, inputs.shoulderVelocity, inputs.elbowVelocity, 0, 0);
        JointVoltages volts = kinematics.addPID(kinematics.getNeededVoltage(target), target, current);
        sim.setVoltage(volts.shoulderVoltage(), volts.elbowVoltage());
        sim.updateInputs(inputs);
    }

    @Test
    void holdsArmStraightOutWithinRegularLimit() {
        ArmSim sim = new ArmSim();
        KinematicsDynamics kinematics = new KinematicsDynamics();
        ArmIO.ArmIOinputs inputs = new ArmIO.ArmIOinputs();
        ArmPointTraj target = new ArmPointTraj(0, 0, 0, 0, 0, 0);
        for (int i = 0; i < 15 / dt; i++) {
            step(sim, kinematics, inputs, target);
            assertTrue(inputs.shoulderAppliedAmps <= regular && inputs.elbowAppliedAmps <= regular);
        }
        System.out.printf("hold: shoulder %.1f A, elbow %.1f A, shoulder angle %.4f, elbow angle %.4f%n",
            inputs.shoulderAppliedAmps, inputs.elbowAppliedAmps, inputs.shoulderAngle, inputs.elbowAngle);
        assertEquals(0, inputs.shoulderAngle, 0.06);
        assertEquals(0, inputs.elbowAngle, 0.06);
    }

    @Test
    void randomMovesStayWithinLimits() {
        Random random = new Random(1);
        TrapezoidalTrajGenerator generator = new TrapezoidalTrajGenerator();
        double[] peak = new double[2];
        double[] longestAboveRegular = new double[2];
        double worstError = 0;
        double worstSettledSpeed = 0;

        for (int move = 0; move < 300; move++) {
            ArmSim sim = new ArmSim();
            KinematicsDynamics kinematics = new KinematicsDynamics();
            ArmIO.ArmIOinputs inputs = new ArmIO.ArmIOinputs();
            ArmPointTraj start = new ArmPointTraj(0, 0, 0, 0, 0, 0);
            ArmPointTraj goal = new ArmPointTraj(
                (random.nextDouble() * 2 - 1) * Math.PI, -random.nextDouble() * Math.PI, 0, 0, 0, 0);
            ArmTraj traj = generator.createTraj(start, goal, List.of());
            double[] above = new double[2];
            for (double t = 0; t < traj.duration() + 1; t += dt) {
                step(sim, kinematics, inputs, traj.sample(t + dt / 2));
                double[] amps = {inputs.shoulderAppliedAmps, inputs.elbowAppliedAmps};
                for (int j = 0; j < 2; j++) {
                    peak[j] = Math.max(peak[j], amps[j]);
                    above[j] = amps[j] > regular ? above[j] + dt : 0;
                    longestAboveRegular[j] = Math.max(longestAboveRegular[j], above[j]);
                }
            }
            worstError = Math.max(worstError, Math.max(
                Math.abs(goal.shoulderAngle() - inputs.shoulderAngle), Math.abs(goal.elbowAngle() - inputs.elbowAngle)));
            worstSettledSpeed = Math.max(worstSettledSpeed,
                Math.max(Math.abs(inputs.shoulderVelocity), Math.abs(inputs.elbowVelocity)));
        }
        System.out.printf("moves: peak shoulder %.1f A, elbow %.1f A; longest above regular %.2f s, %.2f s; "
            + "worst final error %.3f rad, final speed %.3f rad/s%n",
            peak[0], peak[1], longestAboveRegular[0], longestAboveRegular[1], worstError, worstSettledSpeed);
        for (int j = 0; j < 2; j++) {
            assertTrue(peak[j] <= burst + 0.5); // velocity moves slightly within a substep
            assertTrue(longestAboveRegular[j] < 3);
        }
    }
}
