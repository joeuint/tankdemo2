package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeRollers extends SubsystemBase {
    private final TalonFX m_motor = new TalonFX(60);
    private final TalonFXSimState m_motorSim = m_motor.getSimState();

    private final VoltageOut m_voltageControl = new VoltageOut(0);

    private final FlywheelSim m_sim = new FlywheelSim(
        LinearSystemId.createFlywheelSystem(DCMotor.getKrakenX60(1), 0.001, 1.0),
        DCMotor.getKrakenX60(1)
    );

    public IntakeRollers() {
        var config = new TalonFXConfiguration();

        config.CurrentLimits
            .withStatorCurrentLimit(Amps.of(60));

        config.MotorOutput
            .withInverted(InvertedValue.CounterClockwise_Positive);

        m_motor.getConfigurator().apply(config);
    }

    public void setVoltage(Voltage volts) {
        m_motor.setControl(m_voltageControl.withOutput(volts));
    }

    public Command setVoltageCmd(Supplier<Voltage> volts) {
        return runEnd(
            () -> setVoltage(volts.get()),
            () -> setVoltage(Volts.of(0))
        ).withName("Set Roller Voltage");
    }

    @Override
    public void simulationPeriodic() {
        m_sim.setInput(m_motor.getMotorVoltage().getValue().in(Volts));
        m_sim.update(0.020);

        m_motorSim.setRotorVelocity(RPM.of(m_sim.getAngularVelocityRPM()).in(RotationsPerSecond));
    }
}
