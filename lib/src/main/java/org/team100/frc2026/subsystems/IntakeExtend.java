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
import org.team100.lib.profile.r1.TrapezoidProfileR1;
import org.team100.lib.reference.r1.ProfileReferenceR1;
import org.team100.lib.reference.r1.ReferenceR1;
import org.team100.lib.servo.LinearPositionServo;
import org.team100.lib.servo.OutboardLinearPositionServo;
import org.team100.lib.util.CanId;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.util.MathUtil;

/** Intake must be retracted at startup. */
public class IntakeExtend extends SubsystemBase implements Music {
    private static final boolean ENABLE = true;
    private static final CanId CAN_ID = new CanId(9);
    private static final CanId CAN_ID2 = new CanId(10);
    private static final CANPort busId = CANPort.CAN_S1;
    private static final double gearRatio = 50.0 / 18.0;
    private static final double gearDiameter = 0.025;
    private static final double RETRACTED_POSITION = 0;
    // seems fine, 3/12/26
    private static final double EXTENDED_POSITION = 0.4; // tune this from glass

    private final LinearPositionServo m_servo;
    private final LinearPositionServo m_Servo2;

    public IntakeExtend(LoggerFactory parent, TotalCurrentLog currentLog) {
        LoggerFactory log = parent.type(this);
        LoggerFactory log1 = log.name("Extend Left");
        LoggerFactory log2 = log.name("Extend Right");

        // Mass is zero for now because gravity coordinate doesn't match
        // the mechanism.
        PDynamics dynamics = new PDynamics(0);
        TrapezoidProfileR1 profile = new TrapezoidProfileR1(4, 30, 2);
        ReferenceR1 ref = new ProfileReferenceR1(log, () -> profile, 0.1, 0.05);
        final Motor motor;
        final Motor motor2;
        if (ENABLE && RobotBase.isReal()) {
            // friction test 3/12/26
            Friction friction = new Friction(0.32, 0.32, 0.0, 0.5);
            // tuned 3/12/26
            PIDConstants pid = PIDConstants.makePositionPID(1);
            motor = new KrakenX44Motor(
                    log1, currentLog, CAN_ID, busId,
                    NeutralMode100.COAST, MotorPhase.FORWARD,
                    new CurrentLimit(20, 40),
                    friction, pid);
            motor2 = new KrakenX44Motor(
                    log2, currentLog, CAN_ID2, busId,
                    NeutralMode100.COAST, MotorPhase.REVERSE,
                    new CurrentLimit(20, 40),
                    friction, pid);
        } else {
            motor = new SimulatedMotor(log1, 600);
            motor2 = new SimulatedMotor(log2, 600);
        }
        m_servo = OutboardLinearPositionServo.make(
                log1, motor, dynamics, ref, gearRatio, gearDiameter);
        m_Servo2 = OutboardLinearPositionServo.make(
                log2, motor2, dynamics, ref, gearRatio, gearDiameter);
    }

    /** Current position is out, or nearly so */
    public boolean isOut() {
        return MathUtil.isNear(m_servo.getPosition(), EXTENDED_POSITION, 1)
                &&
                MathUtil.isNear(m_Servo2.getPosition(), EXTENDED_POSITION, 1);
    }

    /**
     * Use a profile to go to the extended position.
     * Ends when complete.
     */
    public Command goToExtendedPosition() {
        return startRun(
                this::reset,
                () -> actuateWithProfile(EXTENDED_POSITION))
                .until(m_servo::atGoal)
                .withName("Intake Extend GoToExtendedPosition");
    }

    /**
     * Use a profile to go to the extended position.
     * Never ends, but stops the motor when interrupted.
     */
    public Command goToExtendedPositionEndlessly() {
        return startRun(
                this::reset,
                () -> actuateWithProfile(EXTENDED_POSITION))
                .finallyDo(this::stopServo)
                .withName("Intake Extend GoToExtendedPositionEndlessly");
    }

    public Command AgitationPosition() {
        return runOnce(this::reset)
                .andThen(
                        Commands.repeatingSequence(
                                run(() -> actuateWithVelocity(0.5)).withTimeout(0.175),
                                run(() -> actuateWithVelocity(-0.5)).withTimeout(0.175)))
                .finallyDo(this::stopServo)
                .withName("Agitiate");
    }

    public Command MoveBackward() {
        return startRun(
                this::reset,
                () -> actuateWithVelocity(-2))
                .finallyDo(this::stopServo)
                .withName("Agitiate");
    }

    public Command MoveForward() {
        return startRun(
                this::reset,
                () -> actuateWithVelocity(2))
                .finallyDo(this::stopServo)
                .withName("Agitiate");
    }

    /** Servo is at goal. False immediately after reset. */
    public boolean atGoal() {
        return m_servo.atGoal() && m_Servo2.atGoal();
    }

    /**
     * Use a profile to go to the retracted position.
     * Never ends.
     */
    public Command goToRetractedPosition() {
        return startRun(
                this::reset,
                () -> actuateWithProfile(RETRACTED_POSITION))
                .withName("Intake Extend GoToRetractedPosition");
    }

    /** Stop and then end -- this is for compositions where doing nothing is OK */
    public Command stopOnce() {
        return runOnce(this::stopServo)
                .withName("Intake Extend Stop Once");
    }

    /** Stop forever */
    public Command stop() {
        return run(this::stopServo)
                .withName("Stop Intake Extend");
    }

    // /** For testing friction only */
    // public Command setVelocity(double rad_S) {
    // return startRun(
    // this::reset,
    // () -> {
    // m_servo.setVelocity(rad_S);
    // m_Servo2.setVelocity(rad_S);
    // })
    // .withName("set velocity");
    // }

    public Command setPosition(double rad) {
        return startRun(
                this::reset,
                () -> {
                    m_servo.setPositionProfiled(rad);
                    m_Servo2.setPositionProfiled(rad);
                })
                .withName("set position");
    }

    @Override
    public Command play(double freq) {
        return run(() -> {
            m_servo.play(freq);
            m_Servo2.play(freq);
        });
    }

    @Override
    public List<Player> players() {
        return List.of(m_servo, m_Servo2);
    }

    private void stopServo() {
        m_servo.stop();
        m_Servo2.stop();
    }

    private void reset() {
        m_servo.reset();
        m_Servo2.reset();
    }

    private void actuateWithProfile(double value) {
        m_servo.setPositionProfiled(value);
        m_Servo2.setPositionProfiled(value);
    }

    private void actuateWithVelocity(double value) {
        m_servo.setVelocity(value);
        m_Servo2.setVelocity(value);
    }

    public boolean atExtendedPosition() {
        return MathUtil.isNear(m_servo.getPosition(), EXTENDED_POSITION, 0.1)
                && MathUtil.isNear(m_Servo2.getPosition(), EXTENDED_POSITION, 0.1);
    }
}
