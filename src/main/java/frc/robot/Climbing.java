package frc.robot;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

public class Climbing {

    private SparkMax leftClimber = new SparkMax(7, MotorType.kBrushed);
    private SparkMax rightClimber = new SparkMax(8, MotorType.kBrushed);

    private SparkMaxConfig leftConfig = new SparkMaxConfig();
    private SparkMaxConfig rightConfig = new SparkMaxConfig();

    @SuppressWarnings("removal")
    public Climbing() {

        leftConfig.inverted(false);
        rightConfig.inverted(true);

        leftConfig.smartCurrentLimit(40);
        rightConfig.smartCurrentLimit(40);

        leftClimber.configure(
            leftConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters
        );

        rightClimber.configure(
            rightConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters
        );
    }

    public void climbUp() {
        leftClimber.set(1.0);
        rightClimber.set(1.0);
    }

    public void climbDown() {
        leftClimber.set(-0.5);
        rightClimber.set(-0.5);
    }

    public void stop() {
        leftClimber.stopMotor();
        rightClimber.stopMotor();
    }
}