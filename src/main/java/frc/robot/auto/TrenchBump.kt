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
import frc.robot.auto.TrenchBump.Step.DriveThroughFuel2
import frc.robot.lib.degrees
import frc.robot.lib.feet
import frc.robot.lib.meters
import frc.robot.lib.seconds
import frc.robot.subsystems.Indexer
import frc.robot.subsystems.Intake
import frc.robot.subsystems.Intake.IntakeState
import frc.robot.subsystems.Shooter
import frc.robot.subsystems.SwerveDrivetrain
import org.littletonrobotics.junction.Logger

class TrenchBump(private val left: Boolean) : Auto {
    enum class Step {
        FuelApproach,
        DriveThroughFuel,
        Rotate,
        AlignToBump,
        DriveToAllianceZone,
        Shoot,
        AlignToTrench,
        DriveToNeutralZone,
        DriveThroughFuel2,
        Rotate2,
        AlignToBump2,
        DriveToAllianceZone2,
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
    private val rotate by FieldRotation(Rotation2d.kCW_90deg, left)
    private val bumpAlign by FieldLocation(5.7.meters, 2.5.meters, Rotation2d(-124.5.degrees), left)
    private val shoot by FieldLocation(3.3.meters, 2.5.meters, Rotation2d(-124.5.degrees), left)
    private val secondSweepStartPoint by
        FieldLocation(3.25.meters, 0.7.meters, Rotation2d.k180deg, left)
    private val closeFuelApproach by if (left) CLOSE_FUEL_APPROACH.hFlip() else CLOSE_FUEL_APPROACH
    private val driveThroughCloseFuel by
        if (left) CLOSE_THROUGH_FUEL.hFlip() else CLOSE_THROUGH_FUEL

    private var step = Step.FuelApproach
    private val shootTimer = Timer()

    override fun init() {
        step = Step.FuelApproach
        Intake.currentState = IntakeState.Intaking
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
                        maxSpeed = 3.0,
                        alwaysMaxSpeed = true,
                    )
                ) {
                    step++
                }
            }
            Step.AlignToBump,
            Step.AlignToBump2 -> {
                if (SwerveDrivetrain.driveToPose(bumpAlign, threshold = 1.0.feet, minSpeed = 1.5)) {
                    step++
                }
            }
            Step.DriveToAllianceZone,
            Step.DriveToAllianceZone2 -> {
                if (SwerveDrivetrain.driveToPose(shoot, threshold = 0.5.feet, maxSpeed = 1.5)) {
                    shootTimer.restart()
                    Shooter.currentState = Shooter.ShooterState.Firing
                    step++
                }
            }
            Step.Shoot,
            Step.Shoot2 -> {
                SwerveDrivetrain.scoreHub()
                if (Indexer.indexingTimer.hasElapsed(1.seconds)) {
                    Intake.currentState = IntakeState.Compacting
                }
                if (shootTimer.hasElapsed(3.0.seconds)) {
                    Shooter.currentState = Shooter.ShooterState.Still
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
                    Intake.currentState = IntakeState.Intaking
                    step++
                }
            }
            Step.DriveToNeutralZone,
            Step.DriveToNeutralZone2 -> {
                if (SwerveDrivetrain.driveToPose(closeFuelApproach, 0.5.feet, minSpeed = 1.5)) {
                    step++
                    Intake.currentState = IntakeState.Intaking
                }
            }
            DriveThroughFuel2 -> {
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
                        rotate,
                        Translation2d(0.0, if (left) 1.0 else -1.0),
                        5.degrees,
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
