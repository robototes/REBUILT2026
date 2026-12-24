package frc.robot.subsystems.auto.BLine;

import static org.junit.jupiter.api.Assertions.*;

import bline.path.HandoffMode;
import bline.path.Path;
import org.junit.jupiter.api.Test;

class BLineMigrationTest {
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
