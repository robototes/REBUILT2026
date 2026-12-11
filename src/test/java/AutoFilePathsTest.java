import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.auto.BLine.Autos;
import frc.robot.util.UnitTestHelpers;
import java.io.File;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

public class AutoFilePathsTest {

  @Test
  public void validatePathFiles() {
    Autos autos = new Autos();
    autos.unitTestInit();
    File[] files = UnitTestHelpers.getAutosFiles();
    File deployDir = new File(UnitTestHelpers.PATHS_PATH);
    if (files == null) return;

    List<String> validFileNames = UnitTestHelpers.getValidFileNames(files);
    List<String> invalidPaths = new ArrayList<>();
    List<Path> tempPaths = autos.getPaths();
    for (Path auto : tempPaths) {

      if (!validFileNames.contains(autos.getMap().get(auto))) {
        invalidPaths.add(
            "Auto '"
                + UnitTestHelpers.getJsonFile(
                        deployDir,
                        autos.getNames().get(autos.getNames().indexOf(autos.getMap().get(auto))))
                    .getName()
                + "' references missing path: "
                + UnitTestHelpers.getJsonFile(
                    deployDir,
                    autos.getNames().get(autos.getNames().indexOf(autos.getMap().get(auto)))));
      }
    }

    if (!invalidPaths.isEmpty()) {
      System.out.println("WARNING: Autos reference invalid path files:");
      for (String invalid : invalidPaths) {
        System.out.println("  - " + invalid);
      }
    } else {
      System.out.println("All autos only reference valid path files");
    }
  }
}
