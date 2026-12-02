package org.team100.frc2026.subsystems;

import java.util.List;

import org.team100.lib.config.CurrentLimit;
import org.team100.lib.config.Friction;
import org.team100.lib.config.PIDConstants;
import org.team100.lib.dynamics.p.PDynamics;
import org.team100.lib.logging.LoggerFactory;
import org.team100.lib.logging.TotalCurrentLog;
import org.team100.lib.motor.Motor;
import org.team100.lib.motor.MotorPhase;
import org.team100.lib.motor.NeutralMode100;
import org.team100.lib.motor.ctre.KrakenX44Motor;
import org.team100.lib.motor.sim.SimulatedMotor;
import org.team100.lib.music.Music;
import org.team100.lib.music.Player;
import org.team100.lib.profile.r1.AccelLimitedVelocityProfileR1;
import org.team100.lib.profile.r1.VelocityProfileR1;
import org.team100.lib.reference.r1.VelocityProfileReferenceR1;
import org.team100.lib.reference.r1.VelocityReferenceR1;
import org.team100.lib.servo.OutboardLinearVelocityServo;
import org.team100.lib.util.CanId;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;

public class Intake extends SubsystemBase implements Music {
    private static final boolean ENABLE = true;
    private static final CanId CAN_ID_1 = new CanId(11);
    private static final CanId CAN_ID_2 = new CanId(12);
    private static final CANPort busId = CANPort.CAN_S1;
    private static final double TOLERANCE_M_S = 1;
    private static final double GEAR_RATIO = 30.0 / 12.0;
    private static final double WHEEL_DIAMETER_M = 0.05;
    private static final double NORMAL_SPEED = 5;

    private final OutboardLinearVelocityServo m_servo1;
    private final OutboardLinearVelocityServo m_servo2;

    public Intake(LoggerFactory parent, TotalCurrentLog currentLog) {
        LoggerFactory log = parent.type(this);
        LoggerFactory log1 = log.name("motor1");
        LoggerFactory log2 = log.name("motor2");
        // equivalent linear dynamics for the actual drum inertia.
        PDynamics dynamics = PDynamics.drum(0.000, 0.025);
        // VelocityProfileR1 profile = new CurrentLimitedExponentialVelocityProfileR1(
        // 10, 10, 20, 30);
        VelocityProfileR1 profile = new AccelLimitedVelocityProfileR1(
                20, 50);
        VelocityReferenceR1 ref = new VelocityProfileReferenceR1(
                log, () -> profile, 1);
        final Motor m1;
        final Motor m2;
        if (ENABLE && RobotBase.isReal()) {
            // friction test 3/12/26
            Friction friction = new Friction(0.5, 0.5, 0.0, 0.5);
            // tuned 3/12/26
            PIDConstants pid = PIDConstants.makeVelocityPID(0.005);
            m1 = new KrakenX44Motor(
                    log1, currentLog, CAN_ID_1, busId, NeutralMode100.COAST, MotorPhase.FORWARD,
                    new CurrentLimit(50, 60), friction, pid);
            m2 = new KrakenX44Motor(
                    log2, currentLog, CAN_ID_2, busId, NeutralMode100.COAST, MotorPhase.REVERSE,
                    new CurrentLimit(50, 60), friction, pid);
        } else {
            m1 = new SimulatedMotor(log1, 600);
            m2 = new SimulatedMotor(log2, 600);
        }
        m_servo1 = OutboardLinearVelocityServo.make(
                log1, m1, dynamics, ref, GEAR_RATIO, WHEEL_DIAMETER_M, TOLERANCE_M_S);
        m_servo2 = OutboardLinearVelocityServo.make(
                log2, m2, dynamics, ref, GEAR_RATIO, WHEEL_DIAMETER_M, TOLERANCE_M_S);
    }

    /**
     * Use a profile to spin up the roller to the normal speed.
     * Never ends, but stops the motor when interrupted.
     */
    public Command intake() {
        return startRun(
                this::reset,
                () -> setVelocityProfiled(NORMAL_SPEED))
                // .finallyDo(this::stopMotor)
                .withName("Intake Normal Speed");
    }

    /**
     * Roll backwards to clear jams.
     */
    public Command back() {
        return startRun(
                this::reset,
                () -> setVelocityProfiled(-NORMAL_SPEED))
                .withName("Intake back");
    }

    /** Stop forever */
    public Command stop() {
        return run(this::stopMotor)
                .withName("Stop Intake");
    }

    /** Stop and then end */
    public Command stopOnce() {
        return runOnce(this::stopMotor)
                .withName("Stop Intake Once");
    }

    /** For testing friction only */
    public Command setVelocity(double x) {
        return startRun(
                this::reset,
                () -> {
                    m_servo1.setVelocityProfiled(x);
                    m_servo2.setVelocityProfiled(x);
                })
                .withName("set velocity");
    }

    @Override
    public Command play(double freq) {
        return run(() -> {
            m_servo1.play(freq);
            m_servo2.play(freq);
        });
    }

    @Override
    public List<Player> players() {
        return List.of(m_servo1, m_servo2);
    }

    private void reset() {
        m_servo1.reset();
        m_servo2.reset();
    }

    private void stopMotor() {
        m_servo1.stop();
        m_servo2.stop();
    }

    private void setVelocityProfiled(double velocityM_S) {
        m_servo1.setVelocityProfiled(velocityM_S);
        m_servo2.setVelocityProfiled(velocityM_S);
    }
}
