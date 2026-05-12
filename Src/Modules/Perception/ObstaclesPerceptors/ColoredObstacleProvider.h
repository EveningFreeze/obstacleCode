/**
 * @file ColoredObstacleProvider.h
 *
 * Declaration of a module that detects colored obstacle cylinders
 * (red, blue, yellow) using the ECImage hue and saturation channels.
 *
 * @author Generated
 */

#pragma once

#include "Representations/Infrastructure/CameraInfo.h"
#include "Representations/Infrastructure/FrameInfo.h"
#include "Representations/Perception/ImagePreprocessing/CameraMatrix.h"
#include "Representations/Perception/ImagePreprocessing/ECImage.h"
#include "Representations/Perception/ImagePreprocessing/FieldBoundary.h"
#include "Representations/Perception/ObstaclesPercepts/ColoredObstaclesPercept.h"
#include "Framework/Module.h"
#include <vector>
#include <list>

MODULE(ColoredObstacleProvider,
{,
  REQUIRES(CameraInfo),
  REQUIRES(CameraMatrix),
  REQUIRES(ECImage),
  REQUIRES(FieldBoundary),
  REQUIRES(FrameInfo),
  PROVIDES(ColoredObstaclesPercept),
  LOADS_PARAMETERS(
  {,
    (float)(10.f) minConfidence,                  /**< Minimum confidence to include an obstacle */
    (float)(2500.f) maxDetectionDistance,         /**< Maximum field distance in mm */
    (int)(12) minBlobSize,                        /**< Minimum connected-component pixel count */
    (int)(4) verticalScanStep,                    /**< Row stride when scanning the image */
    (int)(2) horizontalScanStep,                  /**< Column stride when scanning the image */
    (float)(300.f) temporalMatchDistance,         /**< Distance in mm to match obstacles across frames */
    (unsigned)(3) temporalConfirmFrames,          /**< Frames needed to confirm an obstacle */
    (unsigned char)(60) minSaturation,            /**< Minimum saturation for red/yellow */
    (unsigned char)(80) minBlueSaturation,        /**< Higher saturation threshold for blue (to reject field) */
    (Rangei)({0, 20}) redHueRange,               /**< Lower red hue range */
    (Rangei)({235, 255}) redHueRangeHi,           /**< Upper red hue range (hue wraps around) */
    (Rangei)({30, 60}) yellowHueRange,            /**< Yellow hue range */
    (Rangei)({160, 200}) blueHueRange,            /**< Blue hue range */
  }),
});

/**
 * @class ColoredObstacleProvider
 *
 * Detects colored cylindrical obstacles using the ECImage hue/saturation data.
 * Runs on Upper and Lower perception threads.
 */
class ColoredObstacleProvider : public ColoredObstacleProviderBase
{
private:
  /** A horizonal run of same-colored pixels */
  struct Run
  {
    unsigned short y;
    unsigned short fromX;
    unsigned short toX;
    ColoredObstaclesPercept::Color color;

    Run(unsigned short y, unsigned short fromX, unsigned short toX,
        ColoredObstaclesPercept::Color color)
      : y(y), fromX(fromX), toX(toX), color(color) {}
  };

  /** A connected blob (cluster of runs) */
  struct Blob
  {
    unsigned short minX;
    unsigned short maxX;
    unsigned short minY;
    unsigned short maxY;
    int pixelCount;
    ColoredObstaclesPercept::Color color;

    Blob(unsigned short x, unsigned short y, ColoredObstaclesPercept::Color c)
      : minX(x), maxX(x), minY(y), maxY(y), pixelCount(1), color(c) {}

    float centerX() const { return (minX + maxX) / 2.f; }
    float centerY() const { return maxY; } // bottom of blob = ground contact
  };

  /** A temporally tracked obstacle */
  struct TrackedObstacle
  {
    Vector2f position;
    ColoredObstaclesPercept::Color color;
    float confidence;
    unsigned int lastSeen;
    unsigned int seenCount;
    float radius;
  };

  std::list<TrackedObstacle> trackedObstacles; /**< Multi-frame tracking */

  /** Scan image for runs of colored pixels */
  void scanPixelRuns(std::vector<Run>& runs) const;

  /** Merge runs into connected blobs */
  void mergeRunsIntoBlobs(const std::vector<Run>& runs, std::vector<Blob>& blobs) const;

  /** Project blobs to field coordinates and update temporal tracking */
  void updateTracking(const std::vector<Blob>& blobs, ColoredObstaclesPercept& percept);

  /** Clear stale tracked obstacles */
  void cleanupTracking();

  /**
   * Updates the ColoredObstaclesPercept representation.
   * @param coloredObstaclesPercept The provided representation.
   */
  void update(ColoredObstaclesPercept& coloredObstaclesPercept) override;
};
