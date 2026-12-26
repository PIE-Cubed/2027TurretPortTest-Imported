// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Optional;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.Timer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchType;
import org.wpilib.smartdashboard.Field2d;
//import org.wpilib.smartdashboard.SendableChooser;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.Selectable;
import frc.robot.Drive.PositionState;
import frc.robot.util.AllianceUtil;
import frc.robot.util.DriveAssist;
import frc.robot.util.Elastic;
import frc.robot.util.Logger;
import frc.robot.util.DriveAssist.FieldBounds;
import frc.robot.util.DriveAssist.RobotOutline;
import frc.robot.util.Elastic.Notification;
import frc.robot.util.Elastic.NotificationLevel;

/**
 * Remember to feed the robot at least 3 FIRST brand lemons each day to keep it happy and bug-free.
 */
public class Robot extends TimedRobot {
    public static double totalCurrent = 0;

    public static final int FAIL = -1;
    public static final int PASS = 1;
    public static final int DONE = 2;
    public static final int CONT = 3;

    public static final int NEO_CURRENT_LIMIT = 60;
    public static final int NEO_550_CURRENT_LIMIT = 30;
    public static final int VORTEX_CURRENT_LIMIT = 80;

    private static final String kNoAuto = "No Auto";
    // private static final String kTestAuto = "Test Auto";
    private static final String kCenterOutAuto = "Center Outpost Auto";
    private static final String kCenterDepAuto = "Center Depot Auto";
    private static final String kOutpostAuto = "Outpost Auto (Safe)";
    // private static final String kRiskyOutpostAuto = "Outpost Auto (Risky)";
    private static final String kDepotAuto = "Depot Auto (Safe)";
    // private static final String kRiskyDepotAuto = "Depot Auto (Risky)";
    private static final String kMod1 = "Climb";
    private static final String kMod2 = "No Climb";
    private String m_sideSelected;
    private String m_modSelected;
//    private final SendableChooser<String> side_chooser = new SendableChooser<>();
//    private final SendableChooser<String> mod_chooser = new SendableChooser<>();
    private final Selectable<String> side_chooser;
    private final Selectable<String> mod_chooser;

    private TunableBoolean testingRightTurret;
    private TunableDouble  nF;
    private TunableDouble  nP;
    private TunableDouble  nI;
    private TunableDouble  nD;

    private enum WheelState {
        TELEOP,
        LOCK_WHEELS,
        AUTO_DRIVE
    }

    WheelState currentWheelState = WheelState.TELEOP;

    double currentAdjustedHubDistance = 0;

    // private PowerDistribution pdh;

    private final Field2d field2d = new Field2d();

    private Controls controls;
    private Drive drive;
    private Shooter shooter;
    private Hopper hopper;
    private Grabber grabber;
    private Odometry odometry;
    private Auto auto;
    private DriveAssist driveAssist;
    private LED led;

    private Timer dsConnectTimer = new Timer();

    private Optional<Trajectory<SwerveSample>> testAuto;

    /* elastic shooter test */
    private TunableDouble targetRightWheelRPM;
    private TunableDouble targetLeftWheelRPM;

    private TunableDouble targetRightHoodAngleDegrees;
    private TunableDouble targetLeftHoodAngleDegrees;
    /**
     * This function is run when the robot is first started up and should be used for any
     * initialization code.
     */
    public Robot() {
        side_chooser = new Selectable<>();
        mod_chooser  = new Selectable<>();

    //    side_chooser.setDefaultOption("No Auto", kNoAuto);
        side_chooser.addDefault("No Auto", kNoAuto);

        // side_chooser.addOption("Outpost (Risky)", kRiskyOutpostAuto);
       // side_chooser.addOption("Outpost", kOutpostAuto);
        side_chooser.add("Outpost", kOutpostAuto);

        // side_chooser.addOption("Center", kCenterOutAuto);
       // side_chooser.addOption("Center -> Outpost", kCenterOutAuto);
        side_chooser.add("Center -> Outpost", kCenterOutAuto);
        
      //  side_chooser.addOption("Center -> Depot", kCenterDepAuto);
        side_chooser.add("Center -> Depot", kCenterDepAuto);

        // side_chooser.addOption("Depot (Risky)", kRiskyDepotAuto);
      //  side_chooser.addOption("Depot", kDepotAuto);
        side_chooser.add("Depot", kDepotAuto);
        
        // side_chooser.addOption("Test", kTestAuto);
     //   side_chooser.addOption("Magic 8 Ball", "Magic 8 Ball");
        side_chooser.add("Magic 8 Ball", "Magic 8 Ball");

     //   mod_chooser.setDefaultOption("Mod 1", kMod1);
        mod_chooser.addDefault("Mod 1", kMod1);

      //  mod_chooser.addOption("Mod 2", kMod2);
        mod_chooser.add("Mod 2", kMod2);

    //    SmartDashboard.putData("Auto | Side Chooser", side_chooser);
    //    SmartDashboard.putData("Auto | Mod Chooser", mod_chooser);
        Tunables.publish("Auto | Side Chooser", side_chooser);
        Tunables.publish("Auto | Mod Chooser", mod_chooser);

        /*
        SmartDashboard.getBoolean("testingRightTurret", true), 
        SmartDashboard.getNumber("nF", 0), 
        SmartDashboard.getNumber("nP", 0), 
        SmartDashboard.getNumber("nI", 0), 
        SmartDashboard.getNumber("nD", 0)
        */
        testingRightTurret = Tunables.addBoolean("testingRightTurret", true);
        nF                 = Tunables.addDouble("nF", 0.0);
        nP                 = Tunables.addDouble("nP", 0.0);
        nI                 = Tunables.addDouble("nI", 0.0);
        nD                 = Tunables.addDouble("nD", 0.0);
     

        /* Add shooter testing to networkTables/elastic */
        targetRightWheelRPM = Tunables.addDouble("TestShooter/targetRightWheelRPM",        0.0);
        targetLeftWheelRPM  = Tunables.addDouble("TestShooter/targetLeftWheelRPM",        0.0);
        targetRightHoodAngleDegrees = Tunables.addDouble("TestShooter/targetRightHoodAngleDegrees", 0.0);
        targetLeftHoodAngleDegrees  = Tunables.addDouble("TestShooter/targetLeftHoodAngleDegrees", 0.0);

        // Telemetry.log("TargetLeftHoodAngleDegrees", 0);
        // Telemetry.log("TargetLeftWheelRPM", 0);
        // Telemetry.log("TargetRightHoodAngleDegrees", 0);
        // Telemetry.log("TargetRightWheelRPM", 0);

        controls = new Controls();
        drive = new Drive();
        shooter = new Shooter();
        hopper = new Hopper();
        grabber = new Grabber();
        odometry = new Odometry(drive);
        auto = new Auto(drive, shooter, hopper, grabber);
        /*
        driveAssist = new DriveAssist(
            new RobotOutline(
                new Translation2d[] {
                    new Translation2d(UnitConversions.inchesToMeters(0), UnitConversions.inchesToMeters(0)),
                    new Translation2d(UnitConversions.inchesToMeters(0), UnitConversions.inchesToMeters(0)),
                    new Translation2d(UnitConversions.inchesToMeters(0), UnitConversions.inchesToMeters(0)),
                    new Translation2d(UnitConversions.inchesToMeters(0), UnitConversions.inchesToMeters(0))
                }
            ), 
            new FieldBounds("rebuilt_2026_FieldBounds.json"), 
            Drive::getPose, 
            new double[] {SwerveModule.MAX_DRIVE_VEL_MPS, Math.toRadians(SwerveModule.MAX_ROTATE_VEL_DPS)});
    */
        led = new LED();

        shooter.initLeftHood();
        shooter.initRightHood();

        dsConnectTimer.restart();
    //    DriverStation.waitForDsConnection(0);
        dsConnectTimer.stop();

        // Elastic.selectTab("Setup");
        Elastic.sendNotification(
            new Notification(
                NotificationLevel.INFO, 
                "DS Connected in " + dsConnectTimer.get() + " seconds.", 
                MatchState.getMatchType().equals(MatchType.ELIMINATION) ?
                "high cortisol drive team" : "low cortisol drive team"
            )
            .withAutomaticHeight()
            .withDisplaySeconds(5)
        );

        testAuto = Choreo.loadTrajectory("testAuto");
        testAuto.isPresent();
        // this is here so i don't get a warning about "testAuto isn't being used"

        Telemetry.log("targetTurretPos", 0);
        Telemetry.log("demoHoodPos", 0);
        Telemetry.log("demoWheelRPM", 0);
        Telemetry.log("nF", 0);
        Telemetry.log("nP", 0);
        Telemetry.log("nI", 0);
        Telemetry.log("nD", 0);
        Telemetry.log("testingRightTurret", true);
        Telemetry.log("testRPM", 2700);
        Telemetry.log("testHoodAngle", 15);
    }

    /**
     * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
     * that you want ran during disabled, autonomous, teleoperated and test.
     *
     * <p>This runs after the mode specific periodic functions, but before LiveWindow and
     * SmartDashboard integrated updating.
     */
    @Override
    public void robotPeriodic() {
        //led.applyTeamColors();
        //led.applyRSLSync();
        //led.applyPatrioticColors();
        //led.applyHubSync();
        // led.applyHalloween();
        led.applyCoolHalloween();
        led.periodic();

        // Telemetry.log("Voltage", pdh.getVoltage());

        // Odometry and Pose
        odometry.updateVisionEstimators();

        drive.updatePoseEstimator();

        if (odometry.getCamera1Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera1Pose(), Odometry.CAMERA1_STD_DEVS);
            Logger.logStruct("BRSwerveCameraPose", odometry.getCamera1Pose().estimatedPose);
        }

        if (odometry.getCamera2Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera2Pose(), Odometry.CAMERA2_STD_DEVS);
            Logger.logStruct("BLSwerveCameraPose", odometry.getCamera2Pose().estimatedPose);
        }

        if (odometry.getCamera3Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera3Pose(), Odometry.CAMERA3_STD_DEVS);
            Logger.logStruct("FRBarCameraPose", odometry.getCamera3Pose().estimatedPose);
        }

        if (odometry.getCamera4Pose() != null) {
            drive.addVisionMeasurement(odometry.getCamera4Pose(), Odometry.CAMERA4_STD_DEVS);
            Logger.logStruct("FLBarCameraPose", odometry.getCamera4Pose().estimatedPose);
        }

        Logger.logStruct("currentPose2d", drive.getPose());

        field2d.setRobotPose(drive.getPose());
      //  SmartDashboard.putData("Field", field2d);
        Tunables.publish("Field", field2d);

        // // Match Time and Hub State
        double matchTime = MatchState.getMatchTime();
        Telemetry.log("Match Time", matchTime);
        Telemetry.log("Time Until Shift", AllianceUtil.timeUntilHubStateChange(matchTime));
        Telemetry.log("Hub Active", AllianceUtil.isOurHubActive(matchTime));

        shooter.printWheelRPMs();

        m_sideSelected = side_chooser.getSelected();
        m_modSelected = mod_chooser.getSelected();

        drive.printSwerveState();

        totalCurrent = 0;

        shooter.log();
        hopper.log();
        grabber.log();
        drive.log();

        Telemetry.log("currents/totalCurrent", totalCurrent);
    }

    /**
     * This autonomous (along with the chooser code above) shows how to select between different
     * autonomous modes using the dashboard. The sendable chooser code works with the Java
     * SmartDashboard. If you prefer the LabVIEW Dashboard, remove all of the chooser code and
     * uncomment the getString line to get the auto name from the text box below the Gyro
     *
     * <p>You can add additional auto modes by adding additional comparisons to the switch structure
     * below with additional strings. If using the SendableChooser make sure to add them to the
     * chooser code above as well.
     */
    @Override
    public void autonomousStart() {
        m_sideSelected = side_chooser.getSelected();
        m_modSelected = mod_chooser.getSelected();

        Elastic.selectTab("Autonomous");
        Elastic.sendNotification(
            new Notification(
                NotificationLevel.INFO, 
                "Autonomous Start", 
                "Drivers behind the lines..."
            )
            .withAutomaticHeight()
            .withDisplaySeconds(3)
        );

        shooter.zeroTurrets();
    }

    /** This function is called periodically during autonomous. */
    @Override
    public void autonomousPeriodic() {
        boolean modifier = m_modSelected == kMod2;
        Pose2d pose = drive.getPose();
        PositionState positionState = drive.getPositionState();


        switch (m_sideSelected) {
            case kCenterDepAuto:
                auto.centerDepAuto(pose, positionState);
                break;
            case kCenterOutAuto:
                auto.centerOutAuto(pose, positionState);
                break;
            case kOutpostAuto:
                auto.outpostAuto(modifier, pose, positionState);
                break;
            case kDepotAuto:
                auto.depotAuto(modifier, pose, positionState);
                break;
            case kNoAuto:
                break;
            case "Magic 8 Ball":
                auto.eightBallAuto(pose, positionState);
            default:
                // Put default auto code here
                break;
        }
    }

    /** This function is called once when teleop is enabled. */
    @Override
    public void teleopStart() {
        Elastic.selectTab("Teleop");
        Elastic.sendNotification(
            new Notification(
                NotificationLevel.INFO, 
                "Teleop Start", 
                "GO! GO! GO!"
            )
            .withAutomaticHeight()
            .withDisplaySeconds(3)
        );
    }

    /** This function is called periodically during operator control. */
    @Override
    public void teleopPeriodic() {
        wheelControl();
        // testShooterControl();
        shooterControl();
        grabberControl();
        elasticControl();
    }

    /** This function is called once when the robot is disabled. */
    @Override
    public void disabledStart() {}

    /** This function is called periodically when disabled. */
    @Override
    public void disabledPeriodic() {}

    /** This function is called once when test mode is enabled. */
    @Override
    public void utilityStart() {
        // auto.restartTimer();
    }

    /** This function is called periodically during test mode. */
    @Override
    public void utilityPeriodic() {
        //led.periodic();
        //wheelControl();
        // testShooterControl();
        //Telemetry.log("Hub Distance", UnitConversions.metersToInches(drive.getHubDistanceMeters()));
        //grabberControl();
        //shooterControl();

        // auto.choreoPathFollower(testAuto);

        //shooter.setTargetLeftTurretPos(SmartDashboard.getNumber("targetTurretPos", 0));
        //shooter.setTargetRightTurretPos(SmartDashboard.getNumber("targetTurretPos", 0));

        // shooter.setHoodAngle(SmartDashboard.getNumber("demoHoodPos", 0), SmartDashboard.getNumber("demoHoodPos", 0));
        // shooter.setTargetRPMs(SmartDashboard.getNumber("demoWheelRPM", 0), SmartDashboard.getNumber("demoWheelRPM", 0));

        shooter.stopTurrets();
        // shooter.tuneShooter(
        //     SmartDashboard.getBoolean("testingRightTurret", true), 
        //     SmartDashboard.getNumber("testRPM", 2800), 
        //     SmartDashboard.getNumber("testHoodAngle", 15), 
        //     SmartDashboard.getNumber("nF", 0), 
        //     SmartDashboard.getNumber("nP", 0), 
        //     SmartDashboard.getNumber("nI", 0), 
        //     SmartDashboard.getNumber("nD", 0)
        // );
/*
        shooter.configureInbuiltFlywheelPID(
            SmartDashboard.getBoolean("testingRightTurret", true), 
            SmartDashboard.getNumber("nF", 0), 
            SmartDashboard.getNumber("nP", 0), 
            SmartDashboard.getNumber("nI", 0), 
            SmartDashboard.getNumber("nD", 0)
        );
*/
        shooter.configureInbuiltFlywheelPID(testingRightTurret.getAsBoolean(),
                                            nF.getAsDouble(),
                                            nP.getAsDouble(),
                                            nI.getAsDouble(),
                                            nD.getAsDouble());

        boolean shootButton = controls.getShootButton();

        if (shootButton) {
           hopper.indexFuel();
        } else {
           hopper.stopMotors();
        }

        // grabber.jostleGrabber();

        // if (controls.getZeroHoods()) {
        //     shooter.hoodZeroingProgram();
        // }
        // else {
        //     shooter.autoAdjust(true);
        // }

        //shooter.stopHood();
        //shooter.stopWheels();
        //grabber.stopGrabber();
        // grabber.stopWheel();
        // drive.stopWheels();
        
        wheelControl();
    }

    /** This function is called once when the robot is first started up. */
    @Override
    public void simulationStart() {}

    /** This function is called periodically whilst in simulation. */
    @Override
    public void simulationPeriodic() {}

    private void wheelControl() {
        boolean resetGyro = controls.getResetGyro();
        boolean fieldDrive = controls.getFieldDrive();
        boolean lockWheels = controls.getWheelLock();
        boolean driveAssistEnabled = controls.getDriveAssist();

        double forwardPowerFwdPos = controls.getForwardPowerFwdPositive();
        double strafePowerLeftPos = controls.getStrafePowerLeftPositive();
        double rotatePowerCcwPos = controls.getRotatePowerCcwPositive();
        double rightStickY = controls.getRightY();

        currentAdjustedHubDistance = drive.getAdjustedHubDistanceMeters(forwardPowerFwdPos, strafePowerLeftPos, fieldDrive);

        if (resetGyro) {
            drive.resetGyro();
        }

        if (lockWheels) {
            currentWheelState = WheelState.LOCK_WHEELS;
        } else {
            currentWheelState = WheelState.TELEOP;
        }

        if (currentWheelState == WheelState.LOCK_WHEELS) {
            drive.lockWheels();
        } else if (currentWheelState == WheelState.TELEOP) {
            Transform2d adjustedInput = new Transform2d(forwardPowerFwdPos, strafePowerLeftPos, new Rotation2d(rotatePowerCcwPos));

            if (driveAssistEnabled) {
                adjustedInput = driveAssist.adjustInput(adjustedInput, fieldDrive);
            }

            forwardPowerFwdPos = adjustedInput.getX();
            strafePowerLeftPos = adjustedInput.getY();
            rotatePowerCcwPos = adjustedInput.getRotation().getRadians();

            drive.teleopDrive(
                forwardPowerFwdPos,
                strafePowerLeftPos,
                rotatePowerCcwPos,
                fieldDrive,
                drive.getCenterOfRotation(rotatePowerCcwPos, rightStickY)
            );
        }
    }

    public void shooterControl() {
        boolean shootButton = controls.getShootButton();
        boolean reverseIndexer = controls.getReverseIndexer();
        
        boolean shootReady = true;
        PositionState currentPositionState = drive.getPositionState();

        if (currentPositionState == PositionState.TRENCH) {
            shootReady = false;
        }

        // System.out.println("current distance to hub: " + drive.getHubDistance());

        // if (controls.getLeftAdjustReleased()) {
        //     shooter.nudgeTurret(360, 0);
        // }
        
        // if (controls.getRightAdjustReleased()) {
        //     shooter.nudgeTurret(0, 360);
        // }

        boolean revWheels = controls.getManualTurretRevButton() || controls.getShootButton();

        shooter.autoAdjust(
            shootReady, 
            revWheels, 
            drive.getFieldVelocity(), 
            drive.getFieldAcceleration(), 
            controls.getFieldDrive(), 
            true,
            drive.getPose(),
            drive.getPositionState()
        );

        // running this here on its own because it puts its value on smartDashboard for the manipulator to see
        shooter.atTargetRPM();

        if (reverseIndexer) {
            hopper.reverse();
        } else if (shootButton) {
            hopper.indexFuelConsiderTurrets(shooter.getTurretStatus());
        } else {
            hopper.stopMotors();
        }
    }

    public void grabberControl() {
        boolean intakeUp = controls.getIntakeUp();
        boolean intakeDown = controls.getIntakeDown();
        boolean runIntake = controls.getRunIntake() || controls.getIntakeStutterButton();
        boolean reverseIntake = controls.getReverseIntake();
        boolean stutterIntake = controls.getIntakeStutterButtonPressed();
        // boolean shootButton = controls.getShootButton();

        if (stutterIntake) {
            grabber.stutterIntake();
        }

        if (runIntake /*|| shootButton*/) {
            grabber.intake();
        } else if (reverseIntake) {
            grabber.outtake();
        } else {
            grabber.stopWheel();
        }

        if (intakeDown) {
            grabber.lowerGrabber();
        } else if (intakeUp) {
            grabber.raiseGrabber();
        } else {
            grabber.stopGrabber();
        }
    }

    public void elasticControl() {
        PositionState currentPositionState = drive.getPositionState();

        if (currentPositionState == Drive.PositionState.AWAY) {
            Elastic.selectTab("Defense");
        } else {
            if (AllianceUtil.isEndgame(MatchState.getMatchTime())) {
                Elastic.selectTab("Endgame");
            } else {
                if (AllianceUtil.isRedAlliance()) {
                    Elastic.selectTab("Teleop (Red)");
                } else {
                    Elastic.selectTab("Teleop (Blue)");
                }
            }
        }
    }
    
    /*********************************/
    /**********TEST PROGRAMS**********/
    /*********************************/

    public void testShooterControl() {
        boolean shootReady = controls.getPauseTurret();
        boolean shootButton = controls.getShootButton();
        // boolean atTargetRPM = shooter.atTargetRPM();

        // shooter.autoAdjust(false);

        // we always run the flywheel but the hood should be down if we aren't ready
        if (shootReady) {
            shooter.setTargetRPMs(targetRightWheelRPM.get(), targetLeftWheelRPM.get());
            shooter.setHoodAngle(targetLeftHoodAngleDegrees.get(), targetRightHoodAngleDegrees.get());
        } else {
            shooter.stopWheels();
            hopper.stopMotors();
        }

        if (shootButton && shootReady) {
            hopper.indexFuel();
        } else {
            hopper.stopMotors();
        }
    }
}
