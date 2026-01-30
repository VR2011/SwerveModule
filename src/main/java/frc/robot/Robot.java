// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot{
    XboxController controller;
    ChassisSpeeds chassisSpeeds;
    SwerveDriveKinematics kinematics;
    CANBus canbus = new CANBus("drive train");
    Pigeon2 pigeon = new Pigeon2(9,canbus);
    Translation2d frontLeftPos = new Translation2d(0.336,0.336);
    Translation2d frontRightPos =  new Translation2d(0.336,-0.336);
    Translation2d backLeftPos =  new Translation2d(-0.336,0.336);
    Translation2d backRightPos  =  new Translation2d(-0.336,-0.336);
    SwerveModule frontRight;
    SwerveModule frontLeft;
    SwerveModule backLeft;
    SwerveModule backRight;

    public Robot() {
        controller = new XboxController(0);
        kinematics = new SwerveDriveKinematics(frontRightPos,backRightPos,frontLeftPos,backLeftPos);
        frontLeft = new SwerveModule(1,1,5);
        frontRight = new SwerveModule(2,2,6);
        backLeft = new SwerveModule(3,3,7);
        backRight = new SwerveModule(4,4,8);
    }



    @Override
    public void robotPeriodic() {
        chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(MathUtil.applyDeadband(-controller.getLeftY(), 0.09)*2.2, MathUtil.applyDeadband(-controller.getLeftX(), 0.09)*2.2, MathUtil.applyDeadband(-controller.getRightX(), 0.09)*4, pigeon.getRotation2d());
        SwerveModuleState[] states = kinematics.toSwerveModuleStates(chassisSpeeds);
        SwerveModuleState frontLeft = states[0];
        SwerveModuleState frontRight = states[1];
        SwerveModuleState backLeft = states[2];
        SwerveModuleState backRight = states[3];
        this.frontLeft.SetState(frontLeft.speedMetersPerSecond,  frontLeft.angle.getRadians());
        this.frontRight.SetState(frontRight.speedMetersPerSecond,  frontRight.angle.getRadians());
        this.backLeft.SetState(backLeft.speedMetersPerSecond, backLeft.angle.getRadians());
        this.backRight.SetState(backRight.speedMetersPerSecond, backRight.angle.getRadians());
    }


    @Override
    public void autonomousInit() {}
    
    
    @Override
    public void autonomousPeriodic() {}
    
    
    @Override
    public void teleopInit() {}
    
    
    @Override
    public void teleopPeriodic() {}
    
    
    @Override
    public void disabledInit() {}
    
    
    @Override
    public void disabledPeriodic() {}
    
    
    @Override
    public void testInit() {}
    
    
    @Override
    public void testPeriodic() {}
    
    
    @Override
    public void simulationInit() {}
    
    
    @Override
    public void simulationPeriodic() {}
}
