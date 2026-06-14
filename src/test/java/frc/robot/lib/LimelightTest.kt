package frc.robot.lib

import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Rotation3d
import kotlin.test.Test
import kotlin.test.assertEquals

class LimelightTest {
    @Test
    fun `test pose convert`() {
        assertEquals(
            Rotation3d(90.degrees, 90.degrees, 0.degrees),
            Rotation3d(0.degrees, 90.degrees, -90.degrees),
        )
        assertEquals(
            Pose3d(1.0, 0.0, 0.0, Rotation3d.kZero),
            LimelightHelpers.convert(Pose3d(1.0, 0.0, 0.0, Rotation3d.kZero)),
        )
        assertEquals(
            Pose3d(0.0, 1.0, 1.0, Rotation3d.kZero),
            LimelightHelpers.convert(Pose3d(0.0, -1.0, 1.0, Rotation3d.kZero)),
        )
        assertEquals(
            Pose3d(0.0, -1.0, 0.0, Rotation3d(-90.degrees, 90.degrees, 0.degrees)),
            LimelightHelpers.convert(
                Pose3d(0.0, 1.0, 0.0, Rotation3d(90.degrees, 90.degrees, 0.degrees))
            ),
        )

        val startingPose = Pose3d(1.0, 2.0, 3.0, Rotation3d(30.degrees, 60.degrees, 90.degrees))
        assertEquals(startingPose, LimelightHelpers.convert(LimelightHelpers.convert(startingPose)))
    }
}
