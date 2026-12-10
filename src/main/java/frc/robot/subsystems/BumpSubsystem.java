// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

/*
 




  .______        ___       __          ___      .___  ___.      ______    _______    _______    _________
  |   _  \      /   \     |  |        /   \     |   \/   |     |___   \  |   ____|  |____   \  |_____    |
  |  |_)  |    /  ^  \    |  |       /  ^  \    |  \  /  |      ___|  |  |  |___         |  |       /   /
  |   _  <    /  /_\  \   |  |      /  /_\  \   |  |\/|  |     |___  <   |_____  \     /   /       /   /
  |  |_)  |  /  _____  \  |  `----./  _____  \  |  |  |  |      ___|  |   _____| |   /   /___     /   /
  |______/  /__/     \__\ |_______/__/     \__\ |__|  |__|     |______/  |_______/  |________|   /___/
  



*/


package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ClimberConstants;
import frc.robot.Constants.ShuffleboardConstants;

public class BumpSubsystem extends SubsystemBase {

  private SparkMax m_BumpMotor;

  private RelativeEncoder m_encoder;

  public static final SparkMaxConfig primaryMotorConfig = new SparkMaxConfig();

  /** Creates a new BumpSubsystem. */
  
  public BumpSubsystem() {

    m_BumpMotor = new SparkMax(ClimberConstants.kBumpMotorId, MotorType.kBrushless);

    primaryMotorConfig
      .idleMode(ClimberConstants.kPrimaryIdleMode)
      .smartCurrentLimit(ClimberConstants.kPrimaryCurrentLimit)
      .voltageCompensation(12);

      m_BumpMotor.configure(primaryMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    m_encoder = m_BumpMotor.getEncoder();

  }

  public void setClimberSpeed(double speed) {
    m_BumpMotor.set(speed);
  }

  public void stopClimber() {
    m_BumpMotor.set(0);
  }

  public double getEncoderPosition() {
    return m_encoder.getPosition();
  }
  public double getEncoderVelocity() {
    return  m_encoder.getVelocity();
  }

  private GenericEntry climberPositionEntry = ShuffleboardConstants.kClimberTab.add("Climber Position", 0.0)
  .withWidget(BuiltInWidgets.kGraph)
  .withSize(2, 2)
  .withPosition(0, 0)
  .getEntry();
  private GenericEntry climberVelocityEntry = ShuffleboardConstants.kClimberTab.add("Climber Velocity", 0.0)
  .withWidget(BuiltInWidgets.kAccelerometer)
  .withSize(2, 1)
  .withPosition(2, 0)
  .getEntry();
  private GenericEntry primaryMotorCurrent = ShuffleboardConstants.kClimberTab.add("Primary Motor Current", 0.0)
  .withWidget(BuiltInWidgets.kVoltageView)
  .withSize(2, 1)
  .withPosition(4, 0)
  .getEntry();
 
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    climberPositionEntry.setDouble(getEncoderPosition());
    climberVelocityEntry.setDouble(getEncoderVelocity());
    primaryMotorCurrent.setDouble(m_BumpMotor.getOutputCurrent());
  }

}  