package frc.robot.subsystems.auto.BLine;

import frc.robot.lib.BLine.Path;

/**
 * Extends the BLine Path class with additional autonomous configuration.
 *
 * <p>Stores an underlying BLine path alongside a handoff threshold, allowing individual autonomous
 * paths to have their own handoff settings.
 */
public class TunedPath extends Path {

  /** Distance remaining on the path at which the handoff condition is reached, in meters. */
  private final double HANDOFF_THRESHOLD_METERS;

  /** The underlying BLine path associated with this TunedPath. */
  private final Path bLinePath;

  /**
   * Constructs a TunedPath with a specified handoff threshold.
   *
   * <p>Loads the requested BLine path and associates it with the provided threshold.
   *
   * @param path Name of the BLine path to load.
   * @param threshold Handoff threshold in meters.
   */
  public TunedPath(String path, double threshold) {
    this.bLinePath = new Path(path);

    this.HANDOFF_THRESHOLD_METERS = threshold;
  }

  /**
   * Constructs a TunedPath using the default handoff threshold of zero meters.
   *
   * @param path Name of the BLine path to load.
   */
  public TunedPath(String path) {
    this.bLinePath = new Path(path);
    this.HANDOFF_THRESHOLD_METERS = 0.0;
  }

  /**
   * Retrieves the handoff threshold associated with a TunedPath.
   *
   * @param instance TunedPath whose threshold should be retrieved.
   * @return Handoff threshold in meters.
   */
  public static double getHandOffThreshold(TunedPath instance) {
    return instance.HANDOFF_THRESHOLD_METERS;
  }

  /**
   * Factory method for creating a TunedPath with a custom handoff threshold.
   *
   * <p>Provides a convenient alternative to explicitly calling the constructor.
   *
   * @param path Name of the BLine path to load.
   * @param threshold Handoff threshold in meters.
   * @return A newly constructed TunedPath.
   */
  public static TunedPath of(String path, double threshold) {
    return new TunedPath(path, threshold);
  }

  /**
   * Retrieves the underlying BLine Path stored inside this TunedPath.
   *
   * <p>Useful when passing the path to methods that expect a regular Path instead of a TunedPath.
   *
   * @param instance TunedPath containing the underlying path.
   * @return The underlying BLine Path.
   */
  public static Path getPath(TunedPath instance) {
    return instance.bLinePath;
  }
}
