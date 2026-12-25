package frc.robot;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import frc.robot.Shooter.TurretStatus;


/** a */
public class Hopper {
    private final double INDEX_POWER_VOLTS = 10;
    private final double KICKER_POWER_VOLTS = 10;

    private final int LEFT_KICKER_ID = 23;
    private final int RIGHT_KICKER_ID = 22;
    private final int LEFT_SPINDEXER_ID = 20;
    private final int RIGHT_SPINDEXER_ID = 21;

    private SparkFlex rightSpindexerMotor = new SparkFlex(CANPort.CAN_S0, RIGHT_SPINDEXER_ID, MotorType.kBrushless);
    private SparkFlexConfig rightSpindexerMotorConfig = new SparkFlexConfig();

    private SparkFlex leftSpindexerMotor = new SparkFlex(CANPort.CAN_S0, LEFT_SPINDEXER_ID, MotorType.kBrushless);
    private SparkFlexConfig leftSpindexerMotorConfig = new SparkFlexConfig();

    private SparkFlex rightKickerMotor = new SparkFlex(CANPort.CAN_S0, RIGHT_KICKER_ID, MotorType.kBrushless);
    private SparkFlexConfig rightKickerMotorConfig = new SparkFlexConfig();

    private SparkFlex leftKickerMotor = new SparkFlex(CANPort.CAN_S0, LEFT_KICKER_ID, MotorType.kBrushless);
    private SparkFlexConfig leftKickerMotorConfig = new SparkFlexConfig();

    public Hopper() {
        rightSpindexerMotorConfig.inverted(false);
        rightSpindexerMotorConfig.smartCurrentLimit(Robot.VORTEX_CURRENT_LIMIT);
        rightSpindexerMotorConfig.disableFollowerMode();
        rightSpindexerMotorConfig.idleMode(IdleMode.kCoast);
        rightSpindexerMotor.configure(rightSpindexerMotorConfig, ResetMode.kNoResetSafeParameters,PersistMode.kPersistParameters);

        leftSpindexerMotorConfig.apply(rightSpindexerMotorConfig);
        leftSpindexerMotorConfig.inverted(true);
        leftSpindexerMotor.configure(leftSpindexerMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

        rightKickerMotorConfig.apply(rightSpindexerMotorConfig);
        rightKickerMotorConfig.inverted(true);
        rightKickerMotor.configure(rightKickerMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

        leftKickerMotorConfig.apply(rightSpindexerMotorConfig);
        leftKickerMotor.configure(leftKickerMotorConfig, ResetMode.kNoResetSafeParameters,PersistMode.kPersistParameters);

        // Telemetry.log("testing/spindexerVoltage", INDEX_POWER_VOLTS);
        // Telemetry.log("testing/kickerVoltage", KICKER_POWER_VOLTS);
    }

    public void log() {
        Telemetry.log("currents/left spin current",  getInputCurrent(leftSpindexerMotor));
        Telemetry.log("currents/left kick current",  getInputCurrent(leftKickerMotor));
        Telemetry.log("currents/right spin current", getInputCurrent(rightSpindexerMotor));
        Telemetry.log("currents/right kick current", getInputCurrent(rightKickerMotor));
/* 
        Robot.totalCurrent += SmartDashboard.getNumber("currents/left spin current",  getInputCurrent(leftSpindexerMotor));
        Robot.totalCurrent += SmartDashboard.getNumber("currents/left kick current",  getInputCurrent(leftKickerMotor));
        Robot.totalCurrent += SmartDashboard.getNumber("currents/right spin current", getInputCurrent(rightSpindexerMotor));
        Robot.totalCurrent += SmartDashboard.getNumber("currents/right kick current", getInputCurrent(rightKickerMotor));
        */
       Robot.totalCurrent += getInputCurrent(leftSpindexerMotor) + getInputCurrent(leftKickerMotor) + getInputCurrent(rightSpindexerMotor) + getInputCurrent(rightKickerMotor);
    }

    public void updateTestVoltage() {
        // INDEX_POWER_VOLTS = SmartDashboard.getNumber("testing/spindexerVoltage", INDEX_POWER_VOLTS);
        // KICKER_POWER_VOLTS = SmartDashboard.getNumber("testing/kickerVoltage", KICKER_POWER_VOLTS);
    }

    private double getInputCurrent(SparkBase motor) {
        return motor.getOutputCurrent().get() * Math.abs(motor.getAppliedOutput().get());
    }

    public void reverse() {
        rightSpindexerMotor.setVoltage(-INDEX_POWER_VOLTS * Math.clamp(1.0 - Math.pow((rightSpindexerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        leftSpindexerMotor.setVoltage(-INDEX_POWER_VOLTS * Math.clamp(1.0 - Math.pow((leftSpindexerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        rightKickerMotor.setVoltage(-KICKER_POWER_VOLTS * Math.clamp(1.0 - Math.pow((rightKickerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        leftKickerMotor.setVoltage(-KICKER_POWER_VOLTS * Math.clamp(1.0 - Math.pow((leftKickerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
    }

    public void indexFuelConsiderTurrets(TurretStatus turretStatus) {
        if (turretStatus == TurretStatus.LEFT_OFF_TARGET) {
            indexRight();
        }
        else if (turretStatus == TurretStatus.RIGHT_OFF_TARGET) {
            indexLeft();
        }
        else if (turretStatus == TurretStatus.BOTH_OFF_TARGET) {
            stopMotors();
        }
        else if (turretStatus == TurretStatus.ON_TARGET) {
            indexFuel();
        }
    }

    public void indexFuel() {
        rightSpindexerMotor.setVoltage(INDEX_POWER_VOLTS * Math.clamp(1.0 - Math.pow((rightSpindexerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        leftSpindexerMotor.setVoltage(INDEX_POWER_VOLTS * Math.clamp(1.0 - Math.pow((leftSpindexerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        rightKickerMotor.setVoltage(KICKER_POWER_VOLTS * Math.clamp(1.0 - Math.pow((rightKickerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        leftKickerMotor.setVoltage(KICKER_POWER_VOLTS * Math.clamp(1.0 - Math.pow((leftKickerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
    }

    public void indexRight() {
        // leftSpindexerMotor.setVoltage(-INDEX_POWER_VOLTS);
        rightSpindexerMotor.setVoltage(INDEX_POWER_VOLTS * Math.clamp(1.0 - Math.pow((rightSpindexerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        rightKickerMotor.setVoltage(KICKER_POWER_VOLTS * Math.clamp(1.0 - Math.pow((rightKickerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        leftSpindexerMotor.stopMotor();
        leftKickerMotor.stopMotor();
    }

    public void indexLeft() {
        // rightSpindexerMotor.setVoltage(-INDEX_POWER_VOLTS);
        leftSpindexerMotor.setVoltage(INDEX_POWER_VOLTS * Math.clamp(1.0 - Math.pow((leftSpindexerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        leftKickerMotor.setVoltage(KICKER_POWER_VOLTS * Math.clamp(1.0 - Math.pow((leftKickerMotor.getMotorTemperature().get() - 45.0) / 45.0, 3), 0, 1));
        rightSpindexerMotor.stopMotor();
        rightKickerMotor.stopMotor();
    }

    // public void kickFuel() {
    //     kickLeft();
    //     kickRight();
    // }

    // public void kickLeft() {
    //     leftKickerMotor.setVoltage(KICKER_POWER_VOLTS);
    // }

    // public void kickRight() {
    //     rightKickerMotor.setVoltage(KICKER_POWER_VOLTS);
    // }

    public void stopMotors() {
        rightSpindexerMotor.stopMotor();
        leftSpindexerMotor.stopMotor();
        rightKickerMotor.stopMotor();
        leftKickerMotor.stopMotor();
    }
}
