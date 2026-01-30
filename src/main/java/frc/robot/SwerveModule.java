package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class SwerveModule {
    private final TalonFX driveMotor;
    private final SparkMax swerveMotor;
    private final CANcoder encoder;
    private final PIDController pid;
    private final CANBus canBus = new CANBus("drive train");

    public SwerveModule(int driveID, int steerID, int encoderID) {
        driveMotor = new TalonFX(driveID, canBus);
        swerveMotor = new SparkMax(steerID, SparkLowLevel.MotorType.kBrushless);
        encoder = new CANcoder(encoderID, canBus);
        pid = new PIDController(0.55, 0, 0);
        pid.enableContinuousInput(-Math.PI, Math.PI);
    }

    public void SetState(double driveVelocity, double angle){
        driveMotor.set(driveVelocity);
        encoder.getAbsolutePosition().refresh();
        swerveMotor.set(pid.calculate(encoder.getAbsolutePosition().getValue().in(Units.Radians), angle));
    }
}

