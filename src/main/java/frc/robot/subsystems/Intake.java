package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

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

public class Intake extends SubsystemBase {
    private final TalonFX m_motor = new TalonFX(40);
    private final TalonFXSimState m_motorSim = m_motor.getSimState();

    private final VoltageOut m_motorVoltage = new VoltageOut(0);

    private final FlywheelSim m_sim = new FlywheelSim(
        LinearSystemId.createFlywheelSystem(DCMotor.getKrakenX60(1), 0.001, 1.0),
        DCMotor.getKrakenX60(1)
    );

    public Intake() {
        var config = new TalonFXConfiguration();

        config.MotorOutput
            .withInverted(InvertedValue.CounterClockwise_Positive);

        // config.CurrentLimits
        //     .withSupplyCurrentLimit(30)
        //     .withStatorCurrentLimit(60)
        //     .withSupplyCurrentLimitEnable(true)
        //     .withStatorCurrentLimitEnable(true);

        m_motor.getConfigurator().apply(config);
    }

    public void setVoltage(Voltage voltage) {
        m_motor.setControl(m_motorVoltage.withOutput(voltage));
    }

    public Command setVoltageCmd(Voltage voltage) {
        return this.runEnd(
            () -> setVoltage(voltage),
            () -> setVoltage(Volts.of(0))
        ).withName("Set Intake Voltage");
    }

    @Override
    public void simulationPeriodic() {
        m_sim.setInput(m_motor.getMotorVoltage().getValueAsDouble());
        m_sim.update(0.020);

        m_motorSim.setRotorVelocity(RPM.of(m_sim.getAngularVelocityRPM()).in(RotationsPerSecond));
    }
}
