package frc.robot.auto

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.wpilibj.Timer
import frc.robot.FieldConstants.AUTO_START_POINT
import frc.robot.FieldConstants.CLOSE_FUEL_APPROACH
import frc.robot.FieldConstants.CLOSE_THROUGH_FUEL
import frc.robot.FieldConstants.FUEL_APPROACH
import frc.robot.FieldConstants.THROUGH_FUEL
import frc.robot.FieldLocation
import frc.robot.FieldRotation
import frc.robot.lib.degrees
import frc.robot.lib.feet
import frc.robot.lib.meters
import frc.robot.lib.seconds
import frc.robot.subsystems.Indexer
import frc.robot.subsystems.Intake
import frc.robot.subsystems.Intake.IntakeState.Compacting
import frc.robot.subsystems.Intake.IntakeState.Intaking
import frc.robot.subsystems.Shooter
import frc.robot.subsystems.SwerveDrivetrain
import org.littletonrobotics.junction.Logger

class TrenchTrench(private val left: Boolean = false) : Auto {

    enum class Step {
        FuelApproach,
        DriveThroughFuel,
        Rotate,
        AlignToDriveBack,
        DriveToAllianceZone,
        DriveToShootPos,
        Shoot,
        AlignToTrench,
        DriveToNeutralZone,
        DriveThroughFuel2,
        Rotate2,
        AlignToDriveBack2,
        DriveToAllianceZone2,
        DriveToShootPos2,
        Shoot2,
        AlignToTrench2,
        DriveToNeutralZone2,
        Finish;

        operator fun inc(): Step {
            return entries.getOrNull(ordinal + 1) ?: this
        }
    }

    private val autoStartPoint by if (left) AUTO_START_POINT.hFlip() else AUTO_START_POINT
    private val fuelApproach by if (left) FUEL_APPROACH.hFlip() else FUEL_APPROACH
    private val fuel by if (left) THROUGH_FUEL.hFlip() else THROUGH_FUEL
    private val preAlignInsideTrench by FieldLocation(4.45, 0.55, Rotation2d.k180deg, left)
    private val shootPos by FieldLocation(3.0, 0.85, Rotation2d.k180deg, left)
    private val secondSweepStartPoint by FieldLocation(3.25, 0.7, Rotation2d.k180deg, left)
    private val rotateEndPoint by FieldLocation(6.0, 0.7, Rotation2d.k180deg, left)
    private val rotate by FieldRotation(if (left) Rotation2d.kCCW_90deg else Rotation2d.kCW_90deg)
    private val rotate2 by FieldRotation(Rotation2d.k180deg)
    private val driveThroughCloseFuel by
        if (left) CLOSE_THROUGH_FUEL.hFlip() else CLOSE_THROUGH_FUEL
    private val closeFuelStart by if (left) CLOSE_FUEL_APPROACH.hFlip() else CLOSE_FUEL_APPROACH

    private var step = Step.FuelApproach
    private val shootTimer = Timer()

    override fun init() {
        step = Step.FuelApproach
        Intake.currentState = Intaking
        Shooter.currentState = Shooter.ShooterState.Still
        SwerveDrivetrain.resetPose(autoStartPoint)
    }

    override fun run() {
        Logger.recordOutput("auto_step", step)
        when (step) {
            Step.FuelApproach -> {
                if (
                    SwerveDrivetrain.driveToPose(
                        fuelApproach,
                        threshold = 1.meters,
                        alwaysMaxSpeed = true,
                    )
                ) {
                    step++
                }
            }
            Step.DriveThroughFuel -> {
                if (
                    SwerveDrivetrain.driveToPose(
                        fuel,
                        threshold = 0.25.feet,
                        maxSpeed = 3.0,
                        alwaysMaxSpeed = true,
                    )
                ) {
                    step++
                }
            }
            Step.Rotate -> {
                if (
                    SwerveDrivetrain.rotateAroundPoint(
                        rotate,
                        Translation2d(0.0, if (left) -1.0 else 1.0),
                        5.degrees,
                        alwaysMaxSpeed = true,
                    )
                ) {
                    step++
                }
            }
            Step.AlignToDriveBack,
            Step.AlignToDriveBack2 -> {
                if (
                    SwerveDrivetrain.driveToPose(
                        rotateEndPoint,
                        threshold = 1.0.feet,
                        minSpeed = 1.0,
                    )
                ) {
                    step++
                }
            }
            Step.DriveToAllianceZone,
            Step.DriveToAllianceZone2 -> {
                if (
                    SwerveDrivetrain.driveToPose(
                        preAlignInsideTrench,
                        threshold = 0.5.feet,
                        minSpeed = 2.0,
                    )
                ) {
                    step++
                }
            }
            Step.DriveToShootPos,
            Step.DriveToShootPos2 -> {
                if (SwerveDrivetrain.driveToPose(shootPos, 0.5.feet, maxSpeed = 2.0)) {
                    Shooter.currentState = Shooter.ShooterState.Firing
                    shootTimer.restart()
                    step++
                }
            }
            Step.Shoot,
            Step.Shoot2 -> {
                SwerveDrivetrain.scoreHub()
                if (Indexer.indexingTimer.hasElapsed(1.0)) {
                    Intake.currentState = Compacting
                }
                if (shootTimer.hasElapsed(3.6.seconds)) {
                    Shooter.currentState = Shooter.ShooterState.Still
                    Intake.currentState = Intaking
                    step++
                }
            }
            Step.AlignToTrench,
            Step.AlignToTrench2 -> {
                if (
                    SwerveDrivetrain.driveToPose(
                        secondSweepStartPoint,
                        0.25.feet,
                        2.5,
                        minSpeed = 1.0,
                    )
                ) {
                    Intake.currentState = Intaking
                    step++
                }
            }
            Step.DriveToNeutralZone,
            Step.DriveToNeutralZone2 -> {
                if (SwerveDrivetrain.driveToPose(closeFuelStart, 0.5.feet, minSpeed = 1.5)) {
                    Intake.currentState = Intaking
                    step++
                }
            }
            Step.DriveThroughFuel2 -> {
                if (
                    SwerveDrivetrain.driveToPose(
                        driveThroughCloseFuel,
                        2.0.feet,
                        maxSpeed = 3.0,
                        alwaysMaxSpeed = true,
                    )
                ) {
                    step++
                }
            }
            Step.Rotate2 -> {
                if (
                    SwerveDrivetrain.rotateAroundPoint(
                        rotate2,
                        Translation2d(0.0, if (left) 1.0 else -1.0),
                        5.0.degrees,
                        alwaysMaxSpeed = true,
                    )
                ) {
                    step++
                }
            }

            Step.Finish -> {
                SwerveDrivetrain.idle()
            }
        }
    }
}
