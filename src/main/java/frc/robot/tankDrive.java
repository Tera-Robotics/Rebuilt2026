package frc.robot;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import java.util.Queue;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;

public class tankDrive {

    public static final double m_yspeedLimiter = 0;
    public static final double m_rotLimiter = 0;
    public static final double kMaxSpeed = 3.0; // 3 meters per second
    public static final double kMaxAngularSpeed = Math.PI; // 1/2 rotation per second
 

    private SparkMax leftMaster = new SparkMax(2, MotorType.kBrushed);
    private SparkMax leftFollower = new SparkMax(3, MotorType.kBrushed);
    private SparkMax rightMaster = new SparkMax(4, MotorType.kBrushed);
    private SparkMax rightFollower = new SparkMax(5, MotorType.kBrushed);

    private SparkMaxConfig leftMasterConfig = new SparkMaxConfig();
    private SparkMaxConfig leftFollowerConfig = new SparkMaxConfig();
    private SparkMaxConfig rightMasterConfig = new SparkMaxConfig();
    private SparkMaxConfig rightFollowerConfig = new SparkMaxConfig();

    private double HIGH_GEAR = 1.0;
    private double MID_GEAR = 0.8;
    private double LOW_GEAR = 0.6;


    private final double[] gears = {LOW_GEAR, MID_GEAR, HIGH_GEAR};
    private int currentGearIndex = 2;

    private DoublePublisher gearPublisher;

    private DifferentialDrive drive =
            new DifferentialDrive(leftMaster, rightMaster);

    @SuppressWarnings("removal")
    public tankDrive() {

        leftFollowerConfig.follow(leftMaster);
        rightFollowerConfig.follow(rightMaster);

        leftMasterConfig.inverted(true);
        rightMasterConfig.inverted(false);

      leftMaster.configure(leftMasterConfig,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kPersistParameters);

    rightMaster.configure(rightMasterConfig,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kPersistParameters);

    leftFollower.configure(leftFollowerConfig,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kPersistParameters);

    rightFollower.configure(rightFollowerConfig,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kPersistParameters);

        var table = NetworkTableInstance.getDefault().getTable("Drive");
        gearPublisher = table.getDoubleTopic("Gear").publish();

        drive.setDeadband(0.05);
        drive.setSafetyEnabled(false);
    }

    public void arcadeDrive(double forward, double turn) {

        double multiplier = gears[currentGearIndex];

        drive.arcadeDrive(
            forward * multiplier,
            turn * 0.8
        );

        gearPublisher.set(multiplier);
    }

    public void stop() {
        drive.stopMotor();
    }

    public void increaseGear() {
        if (currentGearIndex < gears.length - 1) {
            currentGearIndex++;
        }
        gearPublisher.set(gears[currentGearIndex]);
    }

    public void decreaseGear() {
        if (currentGearIndex > 0) {
            currentGearIndex--;
        }
        gearPublisher.set(gears[currentGearIndex]);
    }
}