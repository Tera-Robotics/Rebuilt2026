package frc.robot;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkBase.ControlType;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.BooleanPublisher;

public class HybridSystem {

    private SparkMax intakeAndShooterMotor = new SparkMax(6, MotorType.kBrushless);
    private SparkMaxConfig intakeAndShooterMotorConfig = new SparkMaxConfig();

    private SparkClosedLoopController closedLoopController;

    private final double TARGET_RPM_TO_SHOOTING = 2900;
    private final double TARGET_RPM_TO_COLLECT = 2700;

    private DoublePublisher rpmPublisher;
    private BooleanPublisher readyPublisher;

    @SuppressWarnings("removal")
    public HybridSystem() {

        intakeAndShooterMotorConfig.inverted(true);

        intakeAndShooterMotorConfig.closedLoop
                .p(0.0004)
                .i(0.0)
                .d(0.0)
                .velocityFF(0.00018);

        intakeAndShooterMotor.configure(
                intakeAndShooterMotorConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        closedLoopController = intakeAndShooterMotor.getClosedLoopController();

        var table = NetworkTableInstance.getDefault().getTable("Shooter");
        rpmPublisher = table.getDoubleTopic("RPM").publish();
        readyPublisher = table.getBooleanTopic("ReadyToShoot").publish();
    }

    @SuppressWarnings("removal")
    public void CollectBall() {
        closedLoopController.setReference(TARGET_RPM_TO_COLLECT, ControlType.kVelocity);
    }

    @SuppressWarnings("removal")
    public void ShootingBall() {
        closedLoopController.setReference(TARGET_RPM_TO_SHOOTING, ControlType.kVelocity);
    }

    // usado no autônomo
    @SuppressWarnings("removal")
    public void ShootingBallReverse() {
        closedLoopController.setReference(TARGET_RPM_TO_SHOOTING, ControlType.kVelocity);
    }

    public double getRPM() {
        return intakeAndShooterMotor.getEncoder().getVelocity();
    }

    public void periodic() {

        double rpm = intakeAndShooterMotor.getEncoder().getVelocity();
        boolean ready = Math.abs(rpm - TARGET_RPM_TO_SHOOTING) < 50;

        rpmPublisher.set(rpm);
        readyPublisher.set(ready);
    }

    public boolean isReady() {
        double rpm = intakeAndShooterMotor.getEncoder().getVelocity();
        return Math.abs(rpm - TARGET_RPM_TO_SHOOTING) < 50;
    }

    public void stop() {
        intakeAndShooterMotor.set(0);
    }

     public void expel() {
        intakeAndShooterMotor.set(-0.7);
    }
}