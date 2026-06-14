package frc.robot

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.DriverStation.Alliance.Red
import frc.robot.FieldConstants.MIDPOINT
import frc.robot.lib.inches
import frc.robot.lib.meters
import frc.robot.lib.radians
import kotlin.properties.ReadOnlyProperty
import kotlin.reflect.KProperty

object FieldConstants {
    // Field measurements
    val MIDPOINT = Translation2d(325.61.inches, 158.84.inches)

    // Shooting targets
    val HUB_POSE by FieldLocation(182.11.inches, 158.84.inches)
    val FEED_LEFT_POSE by FieldLocation(2.meters, 6.07.meters)
    val FEED_RIGHT_POSE by FieldLocation(2.meters, 2.meters)

    val AUTO_START_POINT = FieldLocation(4.45.meters, 0.6.meters, Rotation2d.kCCW_90deg)
    val FUEL_APPROACH = FieldLocation(8.5, 0.7, Rotation2d.kCCW_90deg)
    val THROUGH_FUEL = FieldLocation(8.5, 3.0, Rotation2d.kCCW_90deg)
    val CLOSE_FUEL_APPROACH = FieldLocation(6.0, 0.65, Rotation2d.k180deg)
    val CLOSE_THROUGH_FUEL = FieldLocation(5.85, 2.5, Rotation2d.kCCW_90deg)
}

class FieldLocation(
    x: Distance,
    y: Distance,
    rotation: Rotation2d = Rotation2d.kZero,
    mirror: Boolean = false,
) : ReadOnlyProperty<Any, Pose2d> {
    constructor(
        xMeters: Double,
        yMeters: Double,
        rotation: Rotation2d = Rotation2d.kZero,
        mirror: Boolean = false,
    ) : this(xMeters.meters, yMeters.meters, rotation, mirror)

    override operator fun getValue(thisRef: Any, property: KProperty<*>): Pose2d {
        return when (DriverStation.getAlliance().orElse(Red)) {
            Red -> redCoordinate
            else -> blueCoordinate
        }
    }

    /** Flips the field location horizontally along the midline (i.e left to right) */
    fun hFlip() = FieldLocation(blueCoordinate.x, blueCoordinate.y, blueCoordinate.rotation, true)

    val blueCoordinate =
        if (mirror) {
            Pose2d(x.meters, 2.0 * MIDPOINT.y - y.meters, -rotation)
        } else {
            Pose2d(x, y, rotation)
        }
    val redCoordinate = blueCoordinate.rotateAround(MIDPOINT, Rotation2d.k180deg)
}

class FieldRotation(rotation: Rotation2d, mirror: Boolean = false) :
    ReadOnlyProperty<Any, Rotation2d> {
    constructor(angle: Angle, mirror: Boolean = false) : this(Rotation2d(angle.radians), mirror)

    override fun getValue(thisRef: Any, property: KProperty<*>): Rotation2d {
        return when (DriverStation.getAlliance().orElse(Red)) {
            Red -> redRotation
            else -> blueRotation
        }
    }

    val blueRotation = if (mirror) -rotation else rotation
    val redRotation = blueRotation.rotateBy(Rotation2d.k180deg)
}
