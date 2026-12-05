package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.File;
import java.io.IOException;
import java.util.HashMap;
import java.util.Map;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * SwerveConfigTest validates that the YAGSL deploy configuration meets both library directory
 * requirements and physical/tuning sanity thresholds.
 */
public class SwerveConfigTest {

  private static final ObjectMapper mapper = new ObjectMapper();
  private static final File deployDir = new File("src/main/deploy/swerve/base");
  private static final File modulesDir = new File(deployDir, "modules");

  private static JsonNode swerveDriveJson;
  private static JsonNode pidfPropertiesJson;
  private static JsonNode physicalPropertiesJson;

  @BeforeAll
  static void loadConfigs() throws IOException {
    File swerveFile = new File(deployDir, "swervedrive.json");
    File pidfFile = new File(modulesDir, "pidfproperties.json");
    File physFile = new File(modulesDir, "physicalproperties.json");

    assertTrue(
        swerveFile.exists(),
        "\n[FAIL] Missing file: "
            + swerveFile.getPath()
            + "\n-> ACTION: YAGSL requires swervedrive.json in src/main/deploy/swerve/base/");
    assertTrue(
        pidfFile.exists(),
        "\n[FAIL] Missing file: "
            + pidfFile.getPath()
            + "\n-> ACTION: YAGSL requires modules/pidfproperties.json");
    assertTrue(
        physFile.exists(),
        "\n[FAIL] Missing file: "
            + physFile.getPath()
            + "\n-> ACTION: YAGSL requires modules/physicalproperties.json");

    swerveDriveJson = mapper.readTree(swerveFile);
    pidfPropertiesJson = mapper.readTree(pidfFile);
    physicalPropertiesJson = mapper.readTree(physFile);
  }

  @Test
  @DisplayName("Verify azimuth P gain is sufficiently scaled for rotation units")
  void testAzimuthPNotTooLow() {
    double angleP = pidfPropertiesJson.path("angle").path("p").asDouble(0.0);

    assertTrue(
        angleP > 2.0,
        String.format(
            "\n[PROBLEM] In modules/pidfproperties.json, 'angle.p' is set to %.2f."
                + "\n[WHY] YAGSL/YAMS azimuth control operates in full ROTATIONS (360 deg = 1.0), NOT radians."
                + "\n      At P = %.2f, a 30-deg steering error only commands ~1.0V, which cannot overcome carpet friction."
                + "\n      This causes turning motors to never steer while driving."
                + "\n[ACTION] Open src/main/deploy/swerve/base/modules/pidfproperties.json and change 'angle.p' to 20.0 - 40.0 (with d = 0.1 - 0.3).\n",
            angleP, angleP));
  }

  @Test
  @DisplayName("Verify NEO 550 azimuth has sufficient gear reduction")
  void testAzimuthGearRatioHasSufficientReductionForNeo550() throws IOException {
    double angleGearRatio =
        physicalPropertiesJson.path("gearing").path("angle").path("gearRatio").asDouble(1.0);

    for (JsonNode modNode : swerveDriveJson.path("modules")) {
      File modFile = new File(modulesDir, modNode.asText());
      assertTrue(
          modFile.exists(), "\n[FAIL] Referenced module file not found: " + modFile.getPath());
      JsonNode moduleJson = mapper.readTree(modFile);

      String angleType = moduleJson.path("angle").path("type").asText();
      if (angleType.toLowerCase().contains("neo550")) {
        assertTrue(
            angleGearRatio >= 20.0,
            String.format(
                "\n[PROBLEM] In modules/physicalproperties.json, 'gearing.angle.gearRatio' is set to %.2f,"
                    + "\n          but module '%s' uses a NEO 550 motor ('%s')."
                    + "\n[WHY] A NEO 550 has very low stall torque and physically cannot steer a swerve wheel without significant reduction."
                    + "\n      A ratio of %.2f is far too low. REV MAXSwerve steering ratio is typically 94.24:1 (or 46.42:1 on some variants)."
                    + "\n[ACTION] Open src/main/deploy/swerve/base/modules/physicalproperties.json and set 'gearing.angle.gearRatio' to 94.24.\n",
                angleGearRatio, modNode.asText(), angleType, angleGearRatio));
      }
    }
  }

  @Test
  @DisplayName("Verify all drive and angle CAN IDs are unique and present")
  void testUniqueCanIds() throws IOException {
    Map<Integer, String> seenCanIds = new HashMap<>();

    for (JsonNode modNode : swerveDriveJson.path("modules")) {
      File modFile = new File(modulesDir, modNode.asText());
      assertTrue(
          modFile.exists(), "\n[FAIL] Referenced module file not found: " + modFile.getPath());
      JsonNode moduleJson = mapper.readTree(modFile);

      int driveId = moduleJson.path("drive").path("id").asInt(-1);
      int angleId = moduleJson.path("angle").path("id").asInt(-1);

      assertTrue(driveId >= 0, "\n[FAIL] Missing drive CAN ID in " + modNode.asText());
      assertTrue(angleId >= 0, "\n[FAIL] Missing angle CAN ID in " + modNode.asText());

      assertFalse(
          seenCanIds.containsKey(driveId),
          String.format(
              "\n[PROBLEM] Duplicate CAN ID %d found on %s (drive) and already used by %s."
                  + "\n[ACTION] Assign unique CAN IDs to each motor controller in the module JSON files.\n",
              driveId, modNode.asText(), seenCanIds.get(driveId)));
      seenCanIds.put(driveId, modNode.asText() + " (drive)");

      assertFalse(
          seenCanIds.containsKey(angleId),
          String.format(
              "\n[PROBLEM] Duplicate CAN ID %d found on %s (angle) and already used by %s."
                  + "\n[ACTION] Assign unique CAN IDs to each motor controller in the module JSON files.\n",
              angleId, modNode.asText(), seenCanIds.get(angleId)));
      seenCanIds.put(angleId, modNode.asText() + " (angle)");
    }
  }
}
