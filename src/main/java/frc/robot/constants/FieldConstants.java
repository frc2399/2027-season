package frc.robot.constants;

import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.Distance;
import org.wpilib.driverstation.Alliance;

import java.util.Optional;

public final class FieldConstants {

    public static record Pose(String name) {}

    public static Optional<Alliance> alliance = Optional.empty();

    // values taken from field drawings
    public static final Distance HALF_LENGTH_OF_ROBOT_WITH_BUMPER = Inches.of(15);
    public static final Distance HALF_WIDTH_OF_ROBOT_WITH_BUMPER = Inches.of(15);

}

