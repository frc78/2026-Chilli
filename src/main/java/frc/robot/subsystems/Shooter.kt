package frc.robot.subsystems

import com.ctre.phoenix6.BaseStatusSignal
import com.ctre.phoenix6.SignalLogger
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.controls.*
import com.ctre.phoenix6.hardware.TalonFX
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.sim.TalonFXSimState
import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.kinematics.ChassisSpeeds
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.util.Units
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.wpilibj.RobotBase
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog
import frc.robot.FieldConstants.FEED_LEFT_POSE
import frc.robot.FieldConstants.FEED_RIGHT_POSE
import frc.robot.FieldConstants.HUB_POSE
import frc.robot.OI
import frc.robot.generated.TunerConstants
import frc.robot.lib.*
import frc.robot.lib.HubLut
import frc.robot.lib.ShotParams
import frc.robot.lib.radians
import frc.robot.lib.rotations
import frc.robot.subsystems.Shooter.ShooterState.*
import kotlin.math.abs
import kotlin.math.hypot
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber

object Shooter {

    object Constants {
        //        const val HOOD_GEAR_RATIO = (44.0 / 16.0) * (36.0 / 18.0) * (182.0 / 10.0) //
        // 100.1 : 1
        const val HOOD_GEAR_RATIO =
            (34.0 / 12.0) * (30.0 / 18.0) * (155.0 / 10.0) // from Aidan 4/10/26
        const val FLYWHEEL_GEAR_RATIO = 2.0

        // Thresholds for determining when systems are at their target
        val HOOD_ANGLE_THRESHOLD = 1.5.degrees.rotations
        val FLYWHEEL_VELOCITY_THRESHOLD = 50.rpm.rotationsPerSecond
    }

    // Debouncer for flywheel to allow for expected RPM drops while shooting without
    //  flywheelAtVelocity getting set to false and stopping the feeder
    val flywheelVelocityDebouncer = Debouncer(0.2, Debouncer.DebounceType.kFalling)

    val tuningHoodAngle = LoggedNetworkNumber("shooter/tuningHoodAngleDegrees", 0.0)
    val tuningFlywheelSpeed = LoggedNetworkNumber("shooter/tuningFlywheelSpeedRPM", 0.0)

    // timer for tracking feeder clear
    private val clearTimer = Timer()

    // -----------------------------------------------------
    //                  Motor Setup
    // -----------------------------------------------------
    private val hoodMotor =
        TalonFX(10, TunerConstants.kCANBus).apply {
            val config =
                TalonFXConfiguration().apply {
                    Slot0.apply {
                        kP = 200.0
                        kD = 4.0
                    }
                    SoftwareLimitSwitch.apply {
                        ForwardSoftLimitEnable = true
                        ForwardSoftLimitThreshold = 40.degrees.rotations
                        ReverseSoftLimitEnable = true
                        ReverseSoftLimitThreshold = 0.degrees.rotations
                    }
                    Feedback.FeedbackRotorOffset = -0.026
                    Feedback.apply { SensorToMechanismRatio = Constants.HOOD_GEAR_RATIO }
                    CurrentLimits.apply {
                        StatorCurrentLimit = 40.0
                        SupplyCurrentLimit = 10.0
                    }
                }
            configurator.apply(config)
        }

    private val flywheelMotor =
        TalonFX(11, TunerConstants.kCANBus).apply {
            val config =
                TalonFXConfiguration().apply {
                    Slot0.apply {
                        kP = 999999999.0
                        kS = 8.0
                    }
                    Slot1.apply {
                        kS = .27342
                        kV = .24312
                    }
                    TorqueCurrent.PeakReverseTorqueCurrent = 0.0
                    Feedback.apply { SensorToMechanismRatio = Constants.FLYWHEEL_GEAR_RATIO }
                    MotorOutput.apply { Inverted = InvertedValue.CounterClockwise_Positive }
                    CurrentLimits.apply {
                        SupplyCurrentLimit = 40.0
                        StatorCurrentLimit = 80.0
                    }
                }
            configurator.apply(config)
        }

    private val flywheelFollower1 =
        TalonFX(12, TunerConstants.kCANBus).apply { configurator.apply(TalonFXConfiguration()) }

    // Left motors when looking at back of robot
    private val flywheelFollower2 =
        TalonFX(13, TunerConstants.kCANBus).apply { configurator.apply(TalonFXConfiguration()) }
    private val flywheelFollower3 =
        TalonFX(14, TunerConstants.kCANBus).apply { configurator.apply(TalonFXConfiguration()) }

    // Set up follower behavior
    init {
        flywheelFollower1.setControl(Follower(flywheelMotor.deviceID, MotorAlignmentValue.Aligned))
        flywheelFollower2.setControl(Follower(flywheelMotor.deviceID, MotorAlignmentValue.Opposed))
        flywheelFollower3.setControl(Follower(flywheelMotor.deviceID, MotorAlignmentValue.Opposed))
    }

    private val hoodPositionSignal = hoodMotor.position
    private val hoodClosedLoopErrorSignal = hoodMotor.closedLoopError
    private val flywheelVelocitySignal = flywheelMotor.velocity
    private val flywheelClosedLoopErrorSignal = flywheelMotor.closedLoopError

    val statusSignals =
        arrayOf<BaseStatusSignal>(
            hoodPositionSignal,
            hoodClosedLoopErrorSignal,
            flywheelVelocitySignal,
            flywheelClosedLoopErrorSignal,
        )

    private val hoodControlRequest = PositionVoltage(0.degrees)
    //    private val flywheelControlRequest = VelocityVoltage(0.0.rpm).withSlot(1)
    private val flywheelControlRequest = VelocityTorqueCurrentFOC(0.0.rpm).withSlot(0)

    // -----------------------------------------------------
    //                  State Setup
    // -----------------------------------------------------
    enum class ShooterState {
        // Matchplay
        Still,
        Firing,
        Clearing,
        ManualReverse,

        // Tuning
        PIDTuning,
        ShotTuning,

        // SysId
        SysIdIdle,
        SysIdQuasistaticForward,
        SysIdQuasistaticReverse,
        SysIdDynamicForward,
        SysIdDynamicReverse,
    }

    //    var currentState = ShooterState.ShotTuning
    var currentState = Still

    // -----------------------------------------------------
    //                  SysId Setup
    // -----------------------------------------------------
    private val idleRequest = CoastOut()
    private val sysIdTimer = Timer()
    private val reverse = -(500.0).rpm

    // -----------------------------------------------------
    //              State Machine Implementations
    // -----------------------------------------------------
    fun stateActions() {
        // Run once-per-loop functions
        shotTarget = calculateShotTarget()
        shotParams = calculateShotParams()
        readyToFire = readyToFire()

        // Log shooter-wide info
        Logger.recordOutput("shooter/currentState", currentState)
        Logger.recordOutput("shooter/readyToFire", readyToFire)
        // Log flywheel info
        Logger.recordOutput("shooter/flywheelAtSpeed", flywheelAtSpeed)
        // Log hood info
        Logger.recordOutput("shooter/hoodAtPosition", hoodAtPosition)

        when (currentState) {
            // Matchplay
            Still -> {
                flywheelMotor.setControl(VoltageOut(0.0))
                hoodMotor.setControl(hoodControlRequest.withPosition(0.0.degrees))
            }

            Firing,
            Clearing -> {
                flywheelMotor.setControl(flywheelControlRequest.withVelocity(shotParams.rpm * 1.0))
                // Bandit's hood base angle is 22 deg above horizontal vs drum bot 6 deg
                hoodMotor.setControl(
                    hoodControlRequest.withPosition(shotParams.hoodAngle + 0.degrees)
                )
            }

            ManualReverse -> {
                flywheelMotor.setControl(flywheelControlRequest.withVelocity(reverse))
            }

            // Tuning
            PIDTuning -> {
                if (OI.flywheelPIDTuning() && flywheelVelocity < 1000.rpm)
                    flywheelMotor.setControl(flywheelControlRequest.withVelocity(1000.rpm))
                else flywheelMotor.setControl(VoltageOut(0.volts))
                Logger.recordOutput("shooter/pid_flywheelTarget", 1000)

                if (OI.hoodPIDTuning())
                    hoodMotor.setControl(hoodControlRequest.withPosition(15.degrees))
                Logger.recordOutput("shooter/pid_hoodTarget", 15)
            }

            ShotTuning -> {
                // Set flywheel and hood to tunable values
                if (tuningFlywheelSpeed.get() == 0.0) flywheelMotor.setControl(VoltageOut(0.0))
                else
                    flywheelMotor.setControl(
                        flywheelControlRequest.withVelocity(tuningFlywheelSpeed.get().rpm)
                    )
                hoodMotor.setControl(hoodControlRequest.withPosition(tuningHoodAngle.get().degrees))
            }

            // SysId
            SysIdIdle -> flywheelMotor.setControl(CoastOut())
            SysIdQuasistaticForward -> {
                if (sysIdTimer.hasElapsed(10.0)) {
                    flywheelMotor.setControl(StaticBrake())
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kNone.toString(),
                    )
                } else {
                    flywheelMotor.setVoltage(sysIdTimer.get() * 1.0)
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kQuasistaticForward.toString(),
                    )
                }
            }

            SysIdQuasistaticReverse -> {
                if (sysIdTimer.hasElapsed(10.0)) {
                    flywheelMotor.setControl(StaticBrake())
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kNone.toString(),
                    )
                } else {
                    flywheelMotor.setVoltage(sysIdTimer.get() * -1.0)
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kQuasistaticReverse.toString(),
                    )
                }
            }

            SysIdDynamicForward -> {
                if (sysIdTimer.hasElapsed(4.0)) {
                    flywheelMotor.setControl(StaticBrake())
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kNone.toString(),
                    )
                } else {
                    flywheelMotor.setVoltage(3.0)
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kDynamicForward.toString(),
                    )
                }
            }

            SysIdDynamicReverse -> {
                if (sysIdTimer.hasElapsed(4.0)) {
                    flywheelMotor.setControl(StaticBrake())
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kNone.toString(),
                    )
                } else {
                    flywheelMotor.setVoltage(-3.0)
                    SignalLogger.writeString(
                        "flywheel_state",
                        SysIdRoutineLog.State.kDynamicReverse.toString(),
                    )
                }
            }
        }
    }

    fun stateTransitions() {
        when (currentState) {
            // Matchplay
            Still -> {
                if (OI.shooting()) {
                    currentState = Firing
                } else if (OI.reverseShooter()) {
                    currentState = ManualReverse
                }
            }

            ManualReverse -> {
                if (!OI.reverseShooter()) {
                    currentState = Still
                }
            }
            Firing -> {
                if (!OI.shooting()) {
                    clearTimer.restart()
                    currentState = Clearing
                }
            }

            Clearing -> {
                if (OI.shooting()) currentState = Firing
                else if (clearTimer.hasElapsed(0.15)) {
                    currentState = Still
                }
            }

            // Tuning
            PIDTuning,
            ShotTuning -> Unit

            // SysId
            SysIdIdle -> {
                flywheelMotor.setControl(idleRequest)
                if (OI.shooterSysIdPressed()) {
                    SignalLogger.start()
                    sysIdTimer.restart()
                    currentState = SysIdQuasistaticForward
                }
            }

            SysIdQuasistaticForward -> {
                // If button is released, stop the test
                if (OI.shooterSysIdReleased()) {
                    SignalLogger.stop()
                    currentState = SysIdIdle
                } else if (sysIdTimer.hasElapsed(11.0)) {
                    currentState = SysIdQuasistaticReverse
                    sysIdTimer.restart()
                }
            }

            SysIdQuasistaticReverse -> {
                // If button is released, stop the test
                if (OI.shooterSysIdReleased()) {
                    SignalLogger.stop()
                    currentState = SysIdIdle
                } else if (sysIdTimer.hasElapsed(11.0)) {
                    currentState = SysIdDynamicForward
                    sysIdTimer.restart()
                }
            }

            SysIdDynamicForward -> {
                // If button is released, stop the test
                if (OI.shooterSysIdReleased()) {
                    SignalLogger.stop()
                    currentState = SysIdIdle
                } else if (sysIdTimer.hasElapsed(5.0)) {
                    currentState = SysIdDynamicReverse
                    sysIdTimer.restart()
                }
            }

            SysIdDynamicReverse -> {
                // If button is released, stop the test
                if (OI.shooterSysIdReleased()) {
                    SignalLogger.stop()
                    currentState = SysIdIdle
                } else if (sysIdTimer.hasElapsed(5.0)) {
                    currentState = SysIdIdle
                    sysIdTimer.stop()
                    SignalLogger.stop()
                }
            }
        }
    }

    // -----------------------------------------------------
    //                  Utility Functions
    // -----------------------------------------------------
    /**
     * Checks whether Shooter subsystem is ready to fire, defined by the following:
     * - Shooter is currently in Firing state
     * - Flywheel is at speed
     * - Hood is at position
     */
    var readyToFire = false

    private fun readyToFire() = flywheelAtSpeed && hoodAtPosition

    /**
     * Gets the current shot target. Hub if in own alliance zone, velocity-adjusted feeding target
     * otherwise
     */
    var shotTarget = calculateShotTarget()

    private fun calculateShotTarget(): Translation2d {
        if (SwerveDrivetrain.robotInOwnAllianceZone) return HUB_POSE.translation
        else {
            val robotPose = SwerveDrivetrain.state.Pose
            val baseTarget = robotPose.nearest(listOf(FEED_RIGHT_POSE, FEED_LEFT_POSE)).translation
            val speeds =
                ChassisSpeeds.fromRobotRelativeSpeeds(
                    SwerveDrivetrain.state.Speeds,
                    robotPose.rotation,
                )
            val speedsTranslation =
                Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond)
            return baseTarget -
                (speedsTranslation * 1.15) // TODO tune time scaling for ~avg feed shot time
        }
    }

    /** Current shot parameters, accounting for velocity, distance, etc */
    var shotParams = calculateShotParams()

    private fun calculateShotParams(): ShotParams {
        val robotPose = SwerveDrivetrain.state.Pose.translation
        val lut = if (SwerveDrivetrain.robotInOwnAllianceZone) HubLut else FeedLut
        return lut.getParamsForDistance((robotPose - shotTarget).norm)
    }

    val hoodAngle: Angle
        get() = hoodPositionSignal.value

    val hoodAtPosition
        get() = abs(hoodClosedLoopErrorSignal.value) < Constants.HOOD_ANGLE_THRESHOLD

    val flywheelVelocity: AngularVelocity
        get() = flywheelVelocitySignal.value

    val flywheelAtSpeed
        get() =
            if (RobotBase.isSimulation()) true
            else {
                // closed loop error is negative if the measurement is above the target. We ignore
                // threshold in this direction, only worry about it being less than target
                flywheelVelocityDebouncer.calculate(
                    flywheelClosedLoopErrorSignal.value < Constants.FLYWHEEL_VELOCITY_THRESHOLD
                )
            }

    // -----------------------------------------------------
    //                  Simulation Stuff
    // -----------------------------------------------------
    val hoodSim =
        SingleJointedArmSim(
            DCMotor.getKrakenX44Foc(1),
            Constants.HOOD_GEAR_RATIO,
            111.8.poundSquareInches.kilogramSquareMeters,
            hypot(5.89.inches.meters, 4.448.inches.meters),
            0.0,
            40.degrees.radians,
            false,
            0.0,
        )

    fun simulationInit() {
        hoodMotor.simState.setMotorType(TalonFXSimState.MotorType.KrakenX44)
    }

    fun simulationPeriodic() {
        hoodSim.setInputVoltage(hoodMotor.simState.motorVoltage)
        hoodSim.update(0.02)
        hoodMotor.simState.setRawRotorPosition(
            Units.radiansToRotations(hoodSim.angleRads) * Constants.HOOD_GEAR_RATIO
        )
        hoodMotor.simState.setRotorVelocity(
            Units.radiansToRotations(hoodSim.velocityRadPerSec) * Constants.HOOD_GEAR_RATIO
        )
    }
}
