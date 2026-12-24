package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class MigrationTest {
  @Test
  void subtractsCameraLatencyFromNanosecondTimestamp() {
    assertEquals(12.975, LimelightHelpers.captureTimeSeconds(13_000_000_000L, 25), 1e-9);
  }

  @Test
  void tagsMatchLimelightBlueWallCoordinates() {
    var field = AllianceUtils.FIELD_LAYOUT;
    var tag = field.getTagPose(1).orElseThrow();
    assertEquals(11.878, tag.getX(), 0.001);
    assertEquals(7.425, tag.getY(), 0.001);
    for (var target : field.getTags()) {
      var pose = field.getTagPose(target.getID()).orElseThrow();
      assertTrue(pose.getX() >= 0 && pose.getX() <= field.getFieldLength());
      assertTrue(pose.getY() >= 0 && pose.getY() <= field.getFieldWidth());
    }
  }

  @Test
  void elasticSelectionUsesLegacyTopicsAndClearDropsSelection() {
    var backend = new MockTunableBackend();
    TunableRegistry.registerBackend("SmartDashboard/Auto Chooser", backend);
    try (var chooser = new CustomLoggedDashboardChooser<Integer>("Auto Chooser")) {
      var selection = new AtomicReference<Integer>();
      chooser.onChange(selection::set);
      chooser.addDefaultOption("Idle", 0);
      chooser.addOption("Run", 1);
      assertEquals("String Chooser", chooser.getTunableType());
      backend.setValue("SmartDashboard/Auto Chooser/selected", "Run");
      backend.update();
      assertEquals(1, selection.get());
      assertEquals("Run", backend.getValue("SmartDashboard/Auto Chooser/active", String.class));
      chooser.clearOptions();
      chooser.addDefaultOption("Idle", 0);
      chooser.addOption("Run", 1);
      assertEquals(0, chooser.get());
      assertEquals("Idle", backend.getValue("SmartDashboard/Auto Chooser/active", String.class));
    } finally {
      TunableRegistry.reset();
    }
  }

  @Test
  void replaysLoggedSamplesAndInfersChangesInOlderLogs() {
    var input = new CustomLoggedNetworkNumber("/test/velocity");
    var first = new LogTable(100);
    first.put("test/velocity", 24.0);
    input.fromLog(first);
    assertEquals(24.0, input.getAtomic().value);
    assertEquals(100, input.getAtomic().timestamp);
    var same = new LogTable(200);
    same.put("test/velocity", 24.0);
    input.fromLog(same);
    assertFalse(input.hasChangedSince(100));
    same.put("test/velocity/timestampNs", 190L);
    input.fromLog(same);
    assertTrue(input.hasChangedSince(100));
    var output = new LogTable(300);
    input.toLog(output);
    assertEquals(190L, output.get("test/velocity/timestampNs", 0L));
  }
}
