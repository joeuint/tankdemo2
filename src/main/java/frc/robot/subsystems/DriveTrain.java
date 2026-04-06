package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.controls.Follower;

import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.units.measure.MomentOfInertia;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.simulation.DifferentialDrivetrainSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveTrain extends SubsystemBase {
    private static final double kGearing = 10.0/1.0;
    private static final Distance kWheelRadius = Inches.of(3);
    private static final MomentOfInertia kMOI = KilogramSquareMeters.of(3.7);
    private static final Mass kRobotMass = Kilograms.of(50);
    private static final Distance kTrackWidth = Meters.of(0.546);

    private final TalonFX m_left = new TalonFX(10);
    private final TalonFXSimState m_leftSim = m_left.getSimState();

    private final TalonFX m_right = new TalonFX(11);
    private final TalonFXSimState m_rightSim = m_right.getSimState();

    private final TalonFX m_leftFollower = new TalonFX(12);
    private final TalonFXSimState m_leftFollowerSim = m_leftFollower.getSimState();

    private final TalonFX m_rightFollower = new TalonFX(13);
    private final TalonFXSimState m_rightFollowerSim = m_rightFollower.getSimState();

    private final Pigeon2 m_imu = new Pigeon2(14);
    private final Pigeon2SimState m_imuSim = m_imu.getSimState();

    private final DifferentialDrive m_drive = new DifferentialDrive(m_left::set, m_right::set);
    private final DifferentialDrivetrainSim m_driveSim = new DifferentialDrivetrainSim(
        DCMotor.getKrakenX60(2),
        kGearing,
        kMOI.in(KilogramSquareMeters),
        kRobotMass.in(Kilograms),
        kWheelRadius.in(Meters),
        kTrackWidth.in(Meters),
        null
    );

    private final DifferentialDriveOdometry m_driveOdometry = new DifferentialDriveOdometry(m_imu.getRotation2d(), 0, 0);
    private final Field2d m_field = new Field2d();

    public DriveTrain() {
        var leftConfig = new TalonFXConfiguration();
        var rightConfig = new TalonFXConfiguration();

        leftConfig.MotorOutput.withInverted(InvertedValue.Clockwise_Positive);
        leftConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits.withStatorCurrentLimitEnable(true);
        leftConfig.CurrentLimits.withStatorCurrentLimit(60);

        rightConfig.MotorOutput.withInverted(InvertedValue.Clockwise_Positive);
        rightConfig.MotorOutput.withNeutralMode(NeutralModeValue.Brake);
        rightConfig.CurrentLimits.withStatorCurrentLimitEnable(true);
        rightConfig.CurrentLimits.withStatorCurrentLimit(60);

        m_left.getConfigurator().apply(leftConfig);
        m_right.getConfigurator().apply(rightConfig);
        m_leftFollower.getConfigurator().apply(leftConfig);
        m_rightFollower.getConfigurator().apply(rightConfig);

        m_leftFollower.setControl(new Follower(m_left.getDeviceID(), MotorAlignmentValue.Aligned));
        m_rightFollower.setControl(new Follower(m_right.getDeviceID(), MotorAlignmentValue.Aligned));

        SmartDashboard.putData("Field", m_field);
    }

    private Distance angleToDistance(Angle rotations) {
        var gearedRadians = rotations.in(Radians) / kGearing;
        return kWheelRadius.times(gearedRadians);
    }

    private Angle distanceToAngle(Distance distance) {
        var wheelRotations = distance.in(Meters) / kWheelRadius.in(Meters);
        return Radians.of(wheelRotations * kGearing);
    }

    // velocity versions
    @SuppressWarnings("unused")
    private LinearVelocity angleToDistancePerSecond(AngularVelocity rotationsPerSecond) {
        var gearedRadiansPerSecond = rotationsPerSecond.in(RadiansPerSecond) / kGearing;
        return kWheelRadius.per(Second).times(gearedRadiansPerSecond);
    }

    private AngularVelocity distanceToAnglePerSecond(LinearVelocity distancePerSecond) {
        var wheelRotationsPerSecond = distancePerSecond.in(MetersPerSecond) / kWheelRadius.in(Meters);
        return RadiansPerSecond.of(wheelRotationsPerSecond * kGearing);
    }

    public Command drive(DoubleSupplier xSpeed, DoubleSupplier zRot) {
        return runEnd(() -> {
            m_driveOdometry.update(
                m_imu.getRotation2d(),
                angleToDistance(Rotations.of(m_left.getPosition().getValueAsDouble())).in(Meters),
                angleToDistance(Rotations.of(m_right.getPosition().getValueAsDouble())).in(Meters)
            );

            m_field.setRobotPose(m_driveOdometry.getPoseMeters());

            m_drive.arcadeDrive(xSpeed.getAsDouble(), zRot.getAsDouble());
        }, () -> {}).withName("Drive");
    }



    @Override
    public void simulationPeriodic() {
        m_leftSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        m_rightSim.setSupplyVoltage(RobotController.getBatteryVoltage());
        m_imuSim.setSupplyVoltage(RobotController.getBatteryVoltage());

        m_driveSim.setInputs(
            m_leftSim.getMotorVoltage(),
            m_rightSim.getMotorVoltage()
        );

        m_driveSim.update(0.02);

        m_leftSim.setRawRotorPosition(
            distanceToAngle(Meters.of(m_driveSim.getLeftPositionMeters())).in(Rotations)
        );

        m_leftSim.setRotorVelocity(
            distanceToAnglePerSecond(MetersPerSecond.of(m_driveSim.getLeftVelocityMetersPerSecond())).in(RotationsPerSecond)
        );

        m_rightSim.setRawRotorPosition(
            distanceToAngle(Meters.of(m_driveSim.getRightPositionMeters())).in(Rotations)
        );

        m_rightSim.setRotorVelocity(
            distanceToAnglePerSecond(MetersPerSecond.of(m_driveSim.getRightVelocityMetersPerSecond())).in(RotationsPerSecond)
        );

        m_leftFollowerSim.setRawRotorPosition(
            distanceToAngle(Meters.of(m_driveSim.getLeftPositionMeters())).in(Rotations)
        );

        m_leftFollowerSim.setRotorVelocity(
            distanceToAnglePerSecond(MetersPerSecond.of(m_driveSim.getLeftVelocityMetersPerSecond())).in(RotationsPerSecond)
        );

        m_rightFollowerSim.setRawRotorPosition(
            distanceToAngle(Meters.of(m_driveSim.getRightPositionMeters())).in(Rotations)
        );

        m_rightFollowerSim.setRotorVelocity(
            distanceToAnglePerSecond(MetersPerSecond.of(m_driveSim.getRightVelocityMetersPerSecond())).in(RotationsPerSecond)
        );

        m_imuSim.setRawYaw(m_driveSim.getHeading().getDegrees());
    }
}