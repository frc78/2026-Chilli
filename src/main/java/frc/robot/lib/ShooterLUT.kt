package frc.robot.lib

import edu.wpi.first.math.interpolation.Interpolatable
import edu.wpi.first.math.interpolation.InterpolatingTreeMap
import edu.wpi.first.math.interpolation.InverseInterpolator
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.AngularVelocity

val HubLut =
    ShooterLUT().apply {
        put(1.7, 12.5, 1550)
        put(2.5, 18.0, 1700)
        put(3.09, 23.0, 1750)
        put(3.6, 24.5, 1900)
        put(4.1, 26.0, 2000)
        put(4.65, 27.5, 2175) // double check
        put(5.1, 29.0, 2275)
    }
// TODO test lower hood angles for more range (less gap into hood rollers) (requires high ceilings)
val FeedLut =
    ShooterLUT().apply {
        put(4.09, 30.0, 1650)
        put(4.5, 30.0, 1750)
        put(5.03, 30.0, 1900)
        put(5.68, 30.0, 2050)
        put(6.1, 30.0, 2200)
        put(7.07, 30.0, 2450)
        put(7.68, 30.0, 2700)
        put(8.22, 30.0, 2750)
        put(8.86, 30.0, 2750)
    }

class ShotParams(val hoodAngle: Angle, val rpm: AngularVelocity) : Interpolatable<ShotParams> {

    override fun interpolate(endValue: ShotParams, t: Double): ShotParams {
        return ShotParams(
            hoodAngle.interpolate(endValue.hoodAngle, t),
            rpm.interpolate(endValue.rpm, t),
        )
    }
}

/** Lookup Table (LUT) for a shooter with adjustable flywheel speed and hood angle */
class ShooterLUT {
    /** Distance -> Shot Param LUT */
    private val distanceMap =
        InterpolatingTreeMap(InverseInterpolator.forDouble(), ShotParams::interpolate)

    /**
     * Helper method to accept values from spreadsheet
     *
     * @param distance Robot center distance to target in meters. Should be gotten from vision-based
     *   pose.
     * @param angle Angle of hood in degrees
     * @param rpm Angular velocity of flywheel in rpm
     */
    fun put(distance: Double, angle: Double, rpm: Number) {
        put(distance, ShotParams(angle.degrees, rpm.rpm))
    }

    fun put(distance: Double, params: ShotParams) {
        distanceMap.put(distance, params)
    }

    fun getParamsForDistance(distance: Double): ShotParams {
        return distanceMap[distance]
    }
}
