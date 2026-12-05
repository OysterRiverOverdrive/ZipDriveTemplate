package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * SwerveConfigTest validates that the YAGSL deploy configuration meets both library directory
 * requirements and physical/tuning sanity thresholds.
 *
 * <p>All failures produce actionable diagnostic output: - [PROBLEM]: What configuration value was
 * detected and why it was flagged. - [WHY]: Hardware, physical, or kinematic reasoning behind the
 * rule. - [ACTION]: Direct guidance on which file to edit and what values to use.
 */
public class SwerveConfigTest {

  private static final ObjectMapper mapper = new ObjectMapper();
  private static final File deployDir = new File("src/main/deploy/swerve/base");
  private static final File modulesDir = new File(deployDir, "modules");

  private static JsonNode swerveDriveJson;
  private static JsonNode pidfPropertiesJson;
  private static JsonNode physicalPropertiesJson;

  private static final Set<String> VALID_GYRO_TYPES =
      Set.of(
          "navx",
          "navx3",
          "navx3_can",
          "navx_spi",
          "navx_i2c",
          "navx_usb",
          "pigeon",
          "pigeon2",
          "pigeon2_can",
          "adis16448",
          "adis16470",
          "canandgyro",
          "canandgyro_can",
          "custom");

  private static final Set<String> VALID_GYRO_AXES = Set.of("yaw", "pitch", "roll");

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
  @DisplayName("Verify swerve drive module list integrity")
  void testModuleListIntegrity() {
    JsonNode modulesNode = swerveDriveJson.path("modules");
    assertTrue(
        modulesNode.isArray(),
        "\n[PROBLEM] 'modules' in swervedrive.json must be an array of module files."
            + "\n[ACTION] Add 'modules': [\"frontleft.json\", \"frontright.json\", \"backleft.json\", \"backright.json\"] to swervedrive.json.\n");

    assertEquals(
        4,
        modulesNode.size(),
        String.format(
            "\n[PROBLEM] 'modules' in swervedrive.json has %d module(s). Standard FRC swerve chassis requires exactly 4 modules."
                + "\n[WHY] A 4-wheel swerve drive requires all four corners (front-left, front-right, back-left, back-right)."
                + "\n      Omitting a module or having extra entries breaks kinematics, odometry, and motor initialization."
                + "\n[ACTION] Ensure 'modules' lists exactly the 4 module JSON files:\n"
                + "         [\"frontleft.json\", \"frontright.json\", \"backleft.json\", \"backright.json\"]\n",
            modulesNode.size()));

    Set<String> seen = new HashSet<>();
    boolean hasFL = false;
    boolean hasFR = false;
    boolean hasBL = false;
    boolean hasBR = false;

    for (JsonNode modNode : modulesNode) {
      String modName = modNode.asText();
      assertFalse(
          seen.contains(modName),
          String.format(
              "\n[PROBLEM] Duplicate module '%s' listed in swervedrive.json."
                  + "\n[ACTION] Each module file should appear exactly once in the 'modules' list.\n",
              modName));
      seen.add(modName);

      File modFile = new File(modulesDir, modName);
      assertTrue(
          modFile.exists(),
          String.format(
              "\n[PROBLEM] Referenced module file not found: %s"
                  + "\n[WHY] YAGSL parses each module JSON specified in swervedrive.json."
                  + "\n[ACTION] Create the file in src/main/deploy/swerve/base/modules/%s or remove the reference.\n",
              modFile.getPath(), modName));

      String lower = modName.toLowerCase();
      if (lower.contains("frontleft") || lower.contains("fl")) {
        hasFL = true;
      }
      if (lower.contains("frontright") || lower.contains("fr")) {
        hasFR = true;
      }
      if (lower.contains("backleft") || lower.contains("bl")) {
        hasBL = true;
      }
      if (lower.contains("backright") || lower.contains("br")) {
        hasBR = true;
      }
    }

    assertTrue(
        hasFL && hasFR && hasBL && hasBR,
        String.format(
            "\n[PROBLEM] Swerve module list is missing one or more required robot corners."
                + "\n          Detected: front-left=%b, front-right=%b, back-left=%b, back-right=%b"
                + "\n[WHY] All four chassis corners (FL, FR, BL, BR) must be configured for holonomic swerve drive."
                + "\n[ACTION] Ensure module files are named after their corners (e.g. frontleft.json, frontright.json, backleft.json, backright.json).\n",
            hasFL, hasFR, hasBL, hasBR));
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
  @DisplayName("Verify wheel diameter is in realistic inch range")
  void testWheelDiameterInValidRange() throws IOException {
    double baseDiameter =
        physicalPropertiesJson.path("gearing").path("drive").path("diameter").asDouble(0.0);

    assertTrue(
        baseDiameter >= 2.0 && baseDiameter <= 6.0,
        String.format(
            "\n[PROBLEM] In modules/physicalproperties.json, 'gearing.drive.diameter' is set to %.2f inches."
                + "\n[WHY] YAGSL expects wheel diameter in INCHES (not meters, and not radius)."
                + "\n      Standard FRC swerve wheels are 3.0 inches / 76.2 mm (REV MAXSwerve) or 4.0 inches / 101.6 mm (SDS MK4/MK4i, WCP)."
                + "\n      Entering meters (e.g. 0.0762 m) or radius (e.g. 1.5 inches) will severely distort chassis odometry and velocity."
                + "\n[ACTION] Open src/main/deploy/swerve/base/modules/physicalproperties.json and set 'diameter' to wheel diameter in inches (e.g. 3.0 for 3-inch wheels).\n",
            baseDiameter));

    for (JsonNode modNode : swerveDriveJson.path("modules")) {
      File modFile = new File(modulesDir, modNode.asText());
      JsonNode moduleJson = mapper.readTree(modFile);
      JsonNode modGearing = moduleJson.path("gearing").path("drive");
      if (modGearing.has("diameter")) {
        double modDiameter = modGearing.path("diameter").asDouble(0.0);
        assertTrue(
            modDiameter >= 2.0 && modDiameter <= 6.0,
            String.format(
                "\n[PROBLEM] In %s, module override 'gearing.drive.diameter' is set to %.2f inches."
                    + "\n[WHY] Swerve wheel diameter must be in INCHES between 2.0 inches (50.8 mm) and 6.0 inches (152.4 mm)."
                    + "\n      Standard FRC swerve wheels are 3.0 inches / 76.2 mm (REV MAXSwerve) or 4.0 inches / 101.6 mm (SDS MK4/MK4i, WCP)."
                    + "\n[ACTION] Correct 'gearing.drive.diameter' to the actual wheel diameter in inches in %s.\n",
                modNode.asText(), modDiameter, modNode.asText()));
      }
    }
  }

  @Test
  @DisplayName("Verify drive gear ratio is within realistic FRC reduction range")
  void testDriveGearRatioInValidRange() throws IOException {
    double baseRatio =
        physicalPropertiesJson.path("gearing").path("drive").path("gearRatio").asDouble(0.0);

    assertTrue(
        baseRatio >= 3.0 && baseRatio <= 15.0,
        String.format(
            "\n[PROBLEM] In modules/physicalproperties.json, 'gearing.drive.gearRatio' is %.2f."
                + "\n[WHY] Standard FRC swerve drive reductions range from 4.0:1 to 9.0:1"
                + "\n      (e.g., 4.71:1, 5.08:1, or 5.50:1 for REV MAXSwerve; 5.14:1 to 8.14:1 for SDS MK4)."
                + "\n      A ratio of %.2f is outside standard bounds and will distort motor feedforward and odometry."
                + "\n[ACTION] Open modules/physicalproperties.json and set 'gearing.drive.gearRatio' to your module's drive ratio.\n",
            baseRatio, baseRatio));

    for (JsonNode modNode : swerveDriveJson.path("modules")) {
      File modFile = new File(modulesDir, modNode.asText());
      JsonNode moduleJson = mapper.readTree(modFile);
      JsonNode modGearing = moduleJson.path("gearing").path("drive");
      if (modGearing.has("gearRatio")) {
        double modRatio = modGearing.path("gearRatio").asDouble(0.0);
        assertTrue(
            modRatio >= 3.0 && modRatio <= 15.0,
            String.format(
                "\n[PROBLEM] In %s, module override 'gearing.drive.gearRatio' is %.2f."
                    + "\n[WHY] Swerve drive gear ratios must be within realistic mechanical reduction bounds (3.0:1 to 15.0:1)."
                    + "\n[ACTION] Correct 'gearing.drive.gearRatio' in %s.\n",
                modNode.asText(), modRatio, modNode.asText()));
      }
    }
  }

  @Test
  @DisplayName("Verify module physical locations, units (inches), and quadrant symmetry")
  void testModuleLocationsAndQuadrants() throws IOException {
    Set<String> seenLocations = new HashSet<>();

    for (JsonNode modNode : swerveDriveJson.path("modules")) {
      String modName = modNode.asText();
      File modFile = new File(modulesDir, modName);
      JsonNode moduleJson = mapper.readTree(modFile);

      JsonNode locNode = moduleJson.path("location");
      assertTrue(
          locNode.has("front") && locNode.has("left"),
          String.format(
              "\n[PROBLEM] Module '%s' is missing 'location.front' or 'location.left'."
                  + "\n[ACTION] Add 'location': { \"front\": <inches>, \"left\": <inches> } to %s.\n",
              modName, modName));

      double front = locNode.path("front").asDouble(0.0);
      double left = locNode.path("left").asDouble(0.0);
      double distFromCenter = Math.hypot(front, left);

      assertTrue(
          distFromCenter >= 5.0,
          String.format(
              "\n[PROBLEM] Module '%s' location is (front: %.2f inches, left: %.2f inches), distance from center: %.2f inches."
                  + "\n[WHY] YAGSL expects module coordinates in INCHES from robot center, not meters."
                  + "\n      Values smaller than 5.0 inches often indicate meters were entered (e.g. 0.33 m instead of 13.0 inches),"
                  + "\n      which causes swerve kinematics to command extreme, uncontrollable angular speeds."
                  + "\n[ACTION] In %s, enter module distance from center in INCHES (e.g., 13.25 for a 26.5-inch frame).\n",
              modName, front, left, distFromCenter, modName));

      assertTrue(
          distFromCenter <= 35.0,
          String.format(
              "\n[PROBLEM] Module '%s' distance from center is %.2f inches."
                  + "\n[WHY] FRC robot frame perimeter limits make module distances > 35.0 inches unlikely."
                  + "\n[ACTION] Verify coordinate measurements in %s.\n",
              modName, distFromCenter, modName));

      String locKey = String.format("%.2f,%.2f", front, left);
      assertFalse(
          seenLocations.contains(locKey),
          String.format(
              "\n[PROBLEM] Duplicate module coordinate (%.2f, %.2f) found in '%s'."
                  + "\n[WHY] Each swerve module must occupy a distinct physical quadrant on the chassis."
                  + "\n[ACTION] Ensure each module JSON has its correct unique (front, left) coordinates.\n",
              front, left, modName));
      seenLocations.add(locKey);

      String lowerName = modName.toLowerCase();
      if (lowerName.contains("frontleft") || lowerName.contains("fl")) {
        assertTrue(
            front > 0 && left > 0,
            String.format(
                "\n[PROBLEM] '%s' is located at (front: %.2f, left: %.2f)."
                    + "\n[WHY] WPILib NWU convention: Front-Left module must have positive front (+X) and positive left (+Y)."
                    + "\n[ACTION] Set positive front and positive left in %s.\n",
                modName, front, left, modName));
      } else if (lowerName.contains("frontright") || lowerName.contains("fr")) {
        assertTrue(
            front > 0 && left < 0,
            String.format(
                "\n[PROBLEM] '%s' is located at (front: %.2f, left: %.2f)."
                    + "\n[WHY] WPILib NWU convention: Front-Right module must have positive front (+X) and negative left (-Y)."
                    + "\n[ACTION] Set positive front and negative left in %s.\n",
                modName, front, left, modName));
      } else if (lowerName.contains("backleft") || lowerName.contains("bl")) {
        assertTrue(
            front < 0 && left > 0,
            String.format(
                "\n[PROBLEM] '%s' is located at (front: %.2f, left: %.2f)."
                    + "\n[WHY] WPILib NWU convention: Back-Left module must have negative front (-X) and positive left (+Y)."
                    + "\n[ACTION] Set negative front and positive left in %s.\n",
                modName, front, left, modName));
      } else if (lowerName.contains("backright") || lowerName.contains("br")) {
        assertTrue(
            front < 0 && left < 0,
            String.format(
                "\n[PROBLEM] '%s' is located at (front: %.2f, left: %.2f)."
                    + "\n[WHY] WPILib NWU convention: Back-Right module must have negative front (-X) and negative left (-Y)."
                    + "\n[ACTION] Set negative front and negative left in %s.\n",
                modName, front, left, modName));
      }
    }
  }

  @Test
  @DisplayName("Verify absolute encoder offsets exist, are in degrees, and are calibrated")
  void testAbsoluteEncoderOffsetsAndConfig() throws IOException {
    List<Double> offsets = new ArrayList<>();

    for (JsonNode modNode : swerveDriveJson.path("modules")) {
      String modName = modNode.asText();
      File modFile = new File(modulesDir, modName);
      JsonNode moduleJson = mapper.readTree(modFile);

      JsonNode encNode = moduleJson.path("absoluteEncoder");
      assertTrue(
          encNode.has("type") && !encNode.path("type").asText().isBlank(),
          String.format(
              "\n[PROBLEM] Module '%s' is missing 'absoluteEncoder.type'."
                  + "\n[ACTION] Specify encoder type (e.g., 'revthroughbore_attached', 'cancoder') in %s.\n",
              modName, modName));

      assertTrue(
          moduleJson.has("absoluteEncoderOffset"),
          String.format(
              "\n[PROBLEM] Module '%s' is missing 'absoluteEncoderOffset'."
                  + "\n[ACTION] Add 'absoluteEncoderOffset' in degrees to %s.\n",
              modName, modName));

      double offset = moduleJson.path("absoluteEncoderOffset").asDouble();
      assertTrue(
          offset >= -360.0 && offset <= 360.0,
          String.format(
              "\n[PROBLEM] Module '%s' has 'absoluteEncoderOffset' = %.2f degrees."
                  + "\n[WHY] YAGSL expects absolute encoder offsets in DEGREES (-360 to +360)."
                  + "\n      Offsets with magnitude > 360 typically mean raw sensor counts (e.g. 1024, 2048, 4096 ticks) were entered."
                  + "\n[ACTION] Convert sensor readings to degrees (-360 to 360) and update %s.\n",
              modName, offset, modName));

      offsets.add(offset);
    }

    boolean allZero = offsets.stream().allMatch(o -> Math.abs(o) < 1e-4);
    assertFalse(
        allZero,
        "\n[PROBLEM] All 4 swerve modules have an absoluteEncoderOffset of 0.0 degrees."
            + "\n[WHY] Physical absolute encoders mount at arbitrary orientations during gearbox assembly."
            + "\n      Having all four offsets exactly 0.0 indicates the robot's wheels have never been aligned and calibrated."
            + "\n      When enabled, wheels will point in arbitrary directions."
            + "\n[ACTION] Align all wheels facing forward (bevel gears facing the documented reference direction)"
            + "\n         and record absolute encoder angles into each module's 'absoluteEncoderOffset'.\n");
  }

  @Test
  @DisplayName("Verify gyro configuration and axis definition")
  void testGyroConfiguration() {
    JsonNode gyroNode = swerveDriveJson.path("gyro");
    assertTrue(
        gyroNode.has("type") && !gyroNode.path("type").asText().isBlank(),
        "\n[PROBLEM] In swervedrive.json, 'gyro.type' is missing or blank."
            + "\n[ACTION] Set 'gyro.type' to a supported IMU ('navx', 'pigeon2', 'adis16470', 'custom', etc.).\n");

    String gyroType = gyroNode.path("type").asText().toLowerCase();
    assertTrue(
        VALID_GYRO_TYPES.contains(gyroType),
        String.format(
            "\n[PROBLEM] In swervedrive.json, 'gyro.type' '%s' is not recognized."
                + "\n[WHY] Supported gyro types in YAGSL include: %s."
                + "\n[ACTION] Update 'gyro.type' to one of the supported types.\n",
            gyroType, VALID_GYRO_TYPES));

    String gyroAxis = swerveDriveJson.path("gyroAxis").asText("yaw").toLowerCase();
    assertTrue(
        VALID_GYRO_AXES.contains(gyroAxis),
        String.format(
            "\n[PROBLEM] In swervedrive.json, 'gyroAxis' '%s' is invalid."
                + "\n[WHY] Swerve robot heading must track one of: %s (typically 'yaw')."
                + "\n[ACTION] Set 'gyroAxis' to 'yaw' in swervedrive.json.\n",
            gyroAxis, VALID_GYRO_AXES));

    assertTrue(
        swerveDriveJson.has("gyroInvert"),
        "\n[PROBLEM] In swervedrive.json, 'gyroInvert' boolean is missing."
            + "\n[WHY] WPILib kinematics requires Counter-Clockwise (CCW) positive rotation."
            + "\n      NavX hardware is Clockwise (CW) positive by default, requiring inversion."
            + "\n[ACTION] Add 'gyroInvert': true (or false for Pigeon 2) to swervedrive.json.\n");
  }

  @Test
  @DisplayName("Verify PID gains are non-negative")
  void testPIDConstantsNonNegative() {
    String[] loops = {"drive", "angle"};
    String[] gains = {"p", "i", "d"};

    for (String loop : loops) {
      JsonNode loopNode = pidfPropertiesJson.path(loop);
      for (String gain : gains) {
        double val = loopNode.path(gain).asDouble(0.0);
        assertTrue(
            val >= 0.0,
            String.format(
                "\n[PROBLEM] In modules/pidfproperties.json, '%s.%s' is negative (%.4f)."
                    + "\n[WHY] Negative PID gains produce positive feedback, driving motors to maximum speed uncontrollably."
                    + "\n[ACTION] Ensure all PID gains in pidfproperties.json are zero or positive.\n",
                loop, gain, val));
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
