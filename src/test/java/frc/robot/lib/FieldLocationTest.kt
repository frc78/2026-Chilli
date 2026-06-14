package frc.robot.lib

import edu.wpi.first.math.geometry.Rotation2d
import frc.robot.FieldConstants
import frc.robot.FieldLocation
import frc.robot.FieldRotation
import kotlin.test.Test
import kotlin.test.assertEquals

class FieldLocationTest {

    @Test
    fun `hub mirror`() {
        val HUB_POSE = FieldLocation(182.11.inches, 158.84.inches)

        assertEquals((651.22 - 182.11).inches.meters, HUB_POSE.redCoordinate.x, .01)
        assertEquals((158.84).inches.meters, HUB_POSE.redCoordinate.y, .01)
    }

    @Test
    fun `flip test`() {
        val fieldLocation =
            FieldLocation(
                FieldConstants.MIDPOINT.x,
                FieldConstants.MIDPOINT.y / 2,
                Rotation2d.kCW_90deg,
            )

        val flipped = fieldLocation.hFlip()
        assertEquals(FieldConstants.MIDPOINT.x, flipped.blueCoordinate.x)
        assertEquals(FieldConstants.MIDPOINT.y * 1.5, flipped.blueCoordinate.y, 0.01)
        assertEquals(Rotation2d.kCCW_90deg, flipped.blueCoordinate.rotation)
    }

    @Test
    fun `rotation test`() {
        assertEquals(Rotation2d.kCW_90deg, FieldRotation(Rotation2d.kCCW_90deg).redRotation)
        assertEquals(Rotation2d.kCCW_90deg, FieldRotation(Rotation2d.kCCW_90deg).blueRotation)
        assertEquals(Rotation2d.kZero, FieldRotation(Rotation2d.k180deg).redRotation)
        assertEquals(Rotation2d.k180deg, FieldRotation(Rotation2d.k180deg).blueRotation)
    }
}
