package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeArm extends SubsystemBase {
    private final TalonFX m_motor = new TalonFX(30);
    private final TalonFXSimState m_motorSim = m_motor.getSimState();

    private final MotionMagicVoltage m_motorControl = new MotionMagicVoltage(0);
    private final VoltageOut m_motorVoltage = new VoltageOut(0);

    private final Mechanism2d m_mechanism = new Mechanism2d(90, 90);
    private final MechanismRoot2d m_mechRoot = m_mechanism.getRoot("IntakeArm", 45, 45);
    private final MechanismLigament2d m_mechLigament = m_mechRoot.append(
        new MechanismLigament2d("Intake Arm", 30, 140, 6, new Color8Bit(Color.kOrange))
    );

    private final SingleJointedArmSim m_armSim = new SingleJointedArmSim(
        DCMotor.getKrakenX60(1), 
        30.0/1.0, 
        SingleJointedArmSim.estimateMOI(0.76, 1.0), 
        0.76, 
        Degrees.of(0).in(Radians), 
        Degrees.of(140).in(Radians), 
        true, 
        Degrees.of(140).in(Radians)
    );

    public IntakeArm() {
        var config = new TalonFXConfiguration();

        config.CurrentLimits
            .withSupplyCurrentLimit(30)
            .withSupplyCurrentLimitEnable(true)
            .withStatorCurrentLimit(60);

        config.MotionMagic
            .withMotionMagicCruiseVelocity(RPM.of(13000))
            .withMotionMagicAcceleration(RPM.per(Second).of(20000));

        config.Feedback
            .withRotorToSensorRatio(30.0 / 1.0);

        config.Slot0
            .withKG(0)
            .withKV(1.75)
            .withKP(30)
            .withKI(4);

        m_motor.getConfigurator().apply(config);

        SmartDashboard.putData("IntakeArm Mechanism", m_mechanism);
    }

    public Command setAngle(Supplier<Angle> angle) {
        return runEnd(
            () -> m_motor.setControl(m_motorControl.withPosition(angle.get())),
            () -> m_motor.setControl(m_motorVoltage.withOutput(0))
        ).withName("Set IntakeArmAngle");
    }

    // TODO: Replace this vibecoded trash with use of
    // the TalonFX stuff more. This was a quick hack
    public Command extend() {
        return runEnd(
            () -> m_motor.setControl(m_motorControl.withPosition(Degrees.of(0))),
            () -> m_motor.setControl(m_motorVoltage.withOutput(0))
        ).until(() -> {
            double positionErrorDeg = Math.abs(m_motorControl.getPositionMeasure().in(Degrees) - m_motor.getRotorPosition().getValue().in(Degrees));
            return  positionErrorDeg <= 0.5;
        }).withTimeout(Seconds.of(5))
        .withName("Extend IntakeArm");
    }

    // TODO: ditto
    public Command retract() {
        return runEnd(
            () -> m_motor.setControl(m_motorControl.withPosition(Degrees.of(140))),
            () -> m_motor.setControl(m_motorVoltage.withOutput(0))
        ).until(() -> {
            double positionErrorDeg = Math.abs(m_motorControl.getPositionMeasure().in(Degrees) - m_motor.getRotorPosition().getValue().in(Degrees));
            return positionErrorDeg <= 0.5;
        }).withTimeout(Seconds.of(5))
        .withName("Retract IntakeArm");
    }


    @Override
    public void periodic() {

        m_mechLigament.setAngle(m_motor.getRotorPosition().getValue().in(Degrees));

        SmartDashboard.putNumber("Current Angle", m_motor.getRotorPosition().getValue().in(Degrees));
        SmartDashboard.putNumber("Setpoint Angle", m_motorControl.getPositionMeasure().in(Degrees));
    }

    @Override
    public void simulationPeriodic() {
        m_armSim.setInput(m_motor.getMotorVoltage().getValueAsDouble());

        m_armSim.update(0.02);

        m_motorSim.setRawRotorPosition(Radians.of(m_armSim.getAngleRads()));
        m_motorSim.setRotorVelocity(Radians.per(Second).of(m_armSim.getVelocityRadPerSec()));
    }
}
