package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class FlyWheel extends SubsystemBase {
    private final TalonFX m_motor = new TalonFX(20);
    private final TalonFXSimState m_motorSim = m_motor.getSimState();

    private final VelocityVoltage m_velocityVoltage = new VelocityVoltage(0);
    private final VoltageOut m_voltageOut = new VoltageOut(0);

    private final FlywheelSim m_sim = new FlywheelSim(
        LinearSystemId.createFlywheelSystem(DCMotor.getKrakenX60(1), 0.001, 1.0),
        DCMotor.getKrakenX60(1)
    );

    private AngularVelocity m_velocity = RotationsPerSecond.of(0);

    public FlyWheel() {
        var config = new TalonFXConfiguration();

        config.Slot0
            .withKV(0.11959948)
            .withKP(0.12);

        m_motor.getConfigurator().apply(config);
    }

    public void setVelocity(AngularVelocity velocity) {
        m_motor.setControl(m_velocityVoltage.withVelocity(velocity));
    }

    public void setVoltage(Voltage voltage) {
        m_motor.setControl(m_voltageOut.withOutput(voltage));
    }

    public Command setVelocityCmd() {
        return this.runEnd(
            () -> setVelocity(m_velocity),
            () -> setVoltage(Volts.of(0))
        ).withName("Set FlyWheel Velocity");
    }

    public Command incrementVelocity(Supplier<AngularVelocity> increment) {
        return Commands.runOnce(
            () -> m_velocity = m_velocity.plus(increment.get())
        ).withName("Increment FlyWheel Velocity");
    }

    public Command decrementVelocity(Supplier<AngularVelocity> decrement) {
        return Commands.runOnce(
            () -> m_velocity = m_velocity.minus(decrement.get())
        ).withName("Decrement FlyWheel Velocity");
    }


    @Override
    public void periodic() {
        SmartDashboard.putNumber("FlyWheel Velocity", m_motor.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("FlyWheel Setpoint", m_velocity.in(RotationsPerSecond));
    }

    @Override
    public void simulationPeriodic() {
        m_sim.setInput(m_motor.getMotorVoltage().getValueAsDouble());
        m_sim.update(0.02);

        m_motorSim.setRotorVelocity(RPM.of(m_sim.getAngularVelocityRPM()).in(RotationsPerSecond));
    }
}
