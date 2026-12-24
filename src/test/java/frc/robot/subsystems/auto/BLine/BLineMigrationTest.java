package frc.robot.subsystems.auto.BLine;

import static org.junit.jupiter.api.Assertions.*;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.path.HandoffMode;
import bline.path.Path;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class BLineMigrationTest {
  @Test
  void registeredPathsAreValidAndSetupIsIdempotent() {
    TunableRegistry.registerBackend("", new MockTunableBackend());
    try {
      Autos autos = new Autos();
      autos.unitTestInit();
      assertFalse(autos.getPaths().isEmpty());
      for (var routine : autos.getMap().entrySet()) {
        for (var path : routine.getValue()) {
          assertTrue(Autos.radiusHandoffs(path).isValid(), routine.getKey());
        }
      }
      var start = autos.getMap().get("Single Sweep SOTM TEST").getFirst();
      assertTrue(start.isMirrored());
      autos.unitTestInit();
      assertTrue(start.isMirrored());
    } finally {
      TunableRegistry.reset();
    }
  }

  @Test
  void followerMatchesPreviewAndOnlyResetsOnFirstLeg() {
    var source = new Path("SUPERTEST").setMirrored(true);
    var original = source.getStartPose();
    var pose = new AtomicReference<>(Pose2d.ZERO);
    var mirror = new AtomicBoolean();
    var flip = new AtomicBoolean();
    var builder = new FollowPathV2.Builder(
        DriveType.SWERVE, new Subsystem() {}, pose::get, pose::set,
        ChassisVelocities::new, speeds -> {},
        new PIDController(3, 0, 0), new PIDController(5, 0, 0), new PIDController(2, 0, 0))
        .withShouldFlip(flip::get);
    var first = Autos.buildFollower(builder, source, true, mirror::get);
    var next = Autos.buildFollower(builder, source, false, mirror::get);
    for (boolean red : new boolean[] {false, true}) {
      for (boolean reflected : new boolean[] {false, true}) {
        flip.set(red);
        mirror.set(reflected);
        var preview = Autos.transformedPath(source, red, reflected);
        assertEquals(!reflected, preview.isMirrored());
        assertEquals(red, preview.isFlipped());
        first.initialize();
        try {
          assertEquals(preview.getStartPose(), pose.get());
          first.execute();
          assertTrue(first.getRemainingPathDistanceMeters() > 0);
        } finally {
          first.end(true);
        }
        pose.set(Pose2d.ZERO);
        next.initialize();
        try {
          assertEquals(Pose2d.ZERO, pose.get());
        } finally {
          next.end(true);
        }
      }
    }
    assertEquals(original, source.getStartPose());
  }

  @Test
  void radiusOverrideLeavesAuthoredProgressTargetsIntact() {
    var source = new Path("SOTM TEST");
    var original = source.getPathElements();
    var execution = Autos.radiusHandoffs(source);
    assertTrue(execution.isValid());
    assertEquals(original, source.getPathElements());
    assertTrue(original.stream().anyMatch(element -> mode(element) == HandoffMode.PROGRESS));
    for (var element : execution.getPathElements()) {
      if (element instanceof Path.TranslationTarget || element instanceof Path.Waypoint) {
        assertEquals(HandoffMode.RADIUS, mode(element));
      }
    }
  }

  private static HandoffMode mode(Path.PathElement element) {
    return switch (element) {
      case Path.Waypoint waypoint -> waypoint.translationTarget().handoffMode().orElse(null);
      case Path.TranslationTarget target -> target.handoffMode().orElse(null);
      default -> null;
    };
  }
}
