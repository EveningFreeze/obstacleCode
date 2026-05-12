/**
 * @file ColoredObstacleProvider.cpp
 *
 * Implementation of the ColoredObstacleProvider module.
 * Detects colored cylinders (red/blue/yellow) using ECImage hue/saturation.
 */

#include "ColoredObstacleProvider.h"
#include "Tools/Math/Transformation.h"
#include "Debugging/Annotation.h"
#include "Debugging/DebugDrawings.h"
#include "Debugging/DebugImages.h"
#include "Math/Range.h"

MAKE_MODULE(ColoredObstacleProvider);

// Helper to check if pixel matches a color
static bool isColorPixel(unsigned char hue, unsigned char saturation,
                         ColoredObstaclesPercept::Color& outColor,
                         const Rangei& redHueRange, const Rangei& redHueRangeHi,
                         const Rangei& yellowHueRange, const Rangei& blueHueRange,
                         unsigned char minSaturation, unsigned char minBlueSaturation)
{
  if(saturation >= minSaturation)
  {
    if((hue >= static_cast<unsigned char>(redHueRange.min) && hue <= static_cast<unsigned char>(redHueRange.max)) ||
       (hue >= static_cast<unsigned char>(redHueRangeHi.min) && hue <= static_cast<unsigned char>(redHueRangeHi.max)))
    {
      outColor = ColoredObstaclesPercept::Color::red;
      return true;
    }
    if(hue >= static_cast<unsigned char>(yellowHueRange.min) && hue <= static_cast<unsigned char>(yellowHueRange.max))
    {
      outColor = ColoredObstaclesPercept::Color::yellow;
      return true;
    }
  }
  if(saturation >= minBlueSaturation)
  {
    if(hue >= static_cast<unsigned char>(blueHueRange.min) && hue <= static_cast<unsigned char>(blueHueRange.max))
    {
      outColor = ColoredObstaclesPercept::Color::blue;
      return true;
    }
  }
  return false;
}

void ColoredObstacleProvider::scanPixelRuns(std::vector<Run>& runs) const
{
  const int imageWidth = theCameraInfo.width;
  const int imageHeight = theCameraInfo.height;

  // Determine starting row: skip above field boundary
  int startY = 0;
  if(theFieldBoundary.isValid)
    startY = theFieldBoundary.getBoundaryY(imageWidth / 2);
  startY = std::max(startY, 0) + 20;
  if(startY >= imageHeight)
    startY = imageHeight - 1;

  const auto& hued = theECImage.hued;
  const auto& saturated = theECImage.saturated;

  // Scan each row
  for(int y = startY; y < imageHeight; y += verticalScanStep)
  {
    int runStart = -1;
    ColoredObstaclesPercept::Color currentColor;

    for(int x = 0; x < imageWidth; x += horizontalScanStep)
    {
      ColoredObstaclesPercept::Color color;
      if(isColorPixel(hued[y][x], saturated[y][x], color,
                      redHueRange, redHueRangeHi,
                      yellowHueRange, blueHueRange,
                      minSaturation, minBlueSaturation))
      {
        if(runStart < 0)
        {
          runStart = x;
          currentColor = color;
        }
        else if(color != currentColor)
        {
          // Color changed: finalize previous run
          if(x - runStart > 2)
            runs.emplace_back(static_cast<unsigned short>(y),
                              static_cast<unsigned short>(runStart),
                              static_cast<unsigned short>(x),
                              currentColor);
          runStart = x;
          currentColor = color;
        }
      }
      else
      {
        if(runStart >= 0)
        {
          // End of run
          if(x - runStart > 2)
            runs.emplace_back(static_cast<unsigned short>(y),
                              static_cast<unsigned short>(runStart),
                              static_cast<unsigned short>(x),
                              currentColor);
          runStart = -1;
        }
      }
    }
    // Handle run at end of row
    if(runStart >= 0 && imageWidth - runStart > 2)
    {
      runs.emplace_back(static_cast<unsigned short>(y),
                        static_cast<unsigned short>(runStart),
                        static_cast<unsigned short>(imageWidth),
                        currentColor);
    }
  }
}

void ColoredObstacleProvider::mergeRunsIntoBlobs(
    const std::vector<Run>& runs, std::vector<Blob>& blobs) const
{
  if(runs.empty())
    return;

  // Merge runs into blobs with proper vertical connected-component labeling.
  // blobs accumulates the final blobs. For each row, we try to extend existing
  // blobs downward; runs that don't overlap any existing blob become new blobs.
  auto it = runs.begin();
  while(it != runs.end())
  {
    // Find all runs on the same row
    auto rowEnd = it;
    while(rowEnd != runs.end() && rowEnd->y == it->y)
      ++rowEnd;

    // Try merging each run on this row into existing blobs
    for(auto r = it; r != rowEnd; ++r)
    {
      bool merged = false;
      for(auto& blob : blobs)
      {
        // Check overlap: same color + overlapping x-range
        if(r->color == blob.color && r->fromX <= blob.maxX && r->toX >= blob.minX)
        {
          blob.minX = std::min(blob.minX, r->fromX);
          blob.maxX = std::max(blob.maxX, r->toX);
          blob.minY = std::min(blob.minY, r->y);
          blob.maxY = std::max(blob.maxY, r->y);
          blob.pixelCount += (r->toX - r->fromX);
          merged = true;
          break;
        }
      }
      if(!merged)
      {
        // Start new blob
        blobs.emplace_back(r->fromX, r->y, r->color);
        blobs.back().pixelCount = r->toX - r->fromX;
      }
    }

    it = rowEnd;
  }
}

void ColoredObstacleProvider::updateTracking(
    const std::vector<Blob>& blobs, ColoredObstaclesPercept& percept)
{
  const unsigned int now = theFrameInfo.time;

  // Match current blobs to tracked obstacles
  for(const auto& blob : blobs)
  {
    if(blob.pixelCount < minBlobSize)
      continue;

    // Project blob bottom-center to field coordinates
    Vector2f fieldPos;
    if(!Transformation::imageToRobot(blob.centerX(), blob.centerY(),
                                     theCameraMatrix, theCameraInfo, fieldPos))
      continue;

    // Reject if too far
    if(fieldPos.norm() > maxDetectionDistance)
      continue;

    // Try to match with an existing tracked obstacle
    auto bestMatch = trackedObstacles.end();
    float bestDist = temporalMatchDistance;

    for(auto t = trackedObstacles.begin(); t != trackedObstacles.end(); ++t)
    {
      if(t->color != blob.color)
        continue;
      const float dist = (t->position - fieldPos).norm();
      if(dist < bestDist)
      {
        bestDist = dist;
        bestMatch = t;
      }
    }

    if(bestMatch != trackedObstacles.end())
    {
      // Update existing track: exponential moving average
      const float alpha = 0.3f;
      bestMatch->position = bestMatch->position * (1.f - alpha) + fieldPos * alpha;
      bestMatch->lastSeen = now;
      ++bestMatch->seenCount;
      bestMatch->confidence = std::min(1.f, bestMatch->seenCount / static_cast<float>(temporalConfirmFrames));
    }
    else
    {
      // New track
      TrackedObstacle track;
      track.position = fieldPos;
      track.color = blob.color;
      track.confidence = 1.f / temporalConfirmFrames;
      track.lastSeen = now;
      track.seenCount = 1;
      track.radius = 150.f;
      trackedObstacles.push_back(track);
    }
  }

  // Output confirmed tracked obstacles
  for(const auto& track : trackedObstacles)
  {
    if(track.confidence >= minConfidence && now - track.lastSeen < 500)
    {
      ColoredObstaclesPercept::Obstacle obs;
      obs.centerOnField = track.position;
      obs.color = track.color;
      obs.confidence = track.confidence;
      obs.radius = track.radius;
      percept.obstacles.emplace_back(obs);
    }
  }

  // Cleanup old tracks
  cleanupTracking();
}

void ColoredObstacleProvider::cleanupTracking()
{
  const unsigned int now = theFrameInfo.time;
  auto it = trackedObstacles.begin();
  while(it != trackedObstacles.end())
  {
    if(now - it->lastSeen > 1000 || it->seenCount > 30)
      it = trackedObstacles.erase(it);
    else
      ++it;
  }
}

void ColoredObstacleProvider::update(ColoredObstaclesPercept& coloredObstaclesPercept)
{
  coloredObstaclesPercept.obstacles.clear();

  DECLARE_DEBUG_DRAWING("module:ColoredObstacleProvider:image", "drawingOnImage");
  DECLARE_DEBUG_RESPONSE("module:ColoredObstacleProvider:calibrate");

  // Scan the image for colored pixels
  std::vector<Run> runs;
  scanPixelRuns(runs);

  // Merge runs into connected components
  std::vector<Blob> blobs;
  mergeRunsIntoBlobs(runs, blobs);

  // Debug: draw detected blobs on image
  for(const auto& blob : blobs)
  {
    ColorRGBA drawColor = ColorRGBA::white;
    switch(blob.color)
    {
      case ColoredObstaclesPercept::Color::red:
        drawColor = ColorRGBA::red;
        break;
      case ColoredObstaclesPercept::Color::blue:
        drawColor = ColorRGBA::blue;
        break;
      case ColoredObstaclesPercept::Color::yellow:
        drawColor = ColorRGBA::yellow;
        break;
    }
    RECTANGLE("module:ColoredObstacleProvider:image",
              blob.minX, blob.minY, blob.maxX, blob.maxY,
              2, Drawings::solidPen, drawColor);

    // Debug: print hue/sat values at blob center pixel for calibration
    DEBUG_RESPONSE("module:ColoredObstacleProvider:calibrate")
    {
      const int cx = static_cast<int>(blob.centerX());
      const int cy = static_cast<int>(blob.centerY());
      if(cx >= 0 && cx < theCameraInfo.width && cy >= 0 && cy < theCameraInfo.height)
      {
        const unsigned char h = theECImage.hued[cy][cx];
        const unsigned char s = theECImage.saturated[cy][cx];
        const char* colorName = blob.color == ColoredObstaclesPercept::Color::red ? "RED" :
                                (blob.color == ColoredObstaclesPercept::Color::blue ? "BLUE" : "YELLOW");
        OUTPUT_TEXT("[" << colorName << " blob] center=(" << cx << "," << cy
                    << ") hue=" << static_cast<int>(h) << " sat=" << static_cast<int>(s));
      }
    }
  }

  // Project blobs and update temporal tracking
  updateTracking(blobs, coloredObstaclesPercept);

  // Draw output percept on field
  DEBUG_DRAWING("module:ColoredObstacleProvider:field", "drawingOnField")
  {
    for(const auto& obs : coloredObstaclesPercept.obstacles)
    {
      ColorRGBA drawColor = ColorRGBA::white;
      switch(obs.color)
      {
        case ColoredObstaclesPercept::Color::red:
          drawColor = ColorRGBA::red;
          break;
        case ColoredObstaclesPercept::Color::blue:
          drawColor = ColorRGBA::blue;
          break;
        case ColoredObstaclesPercept::Color::yellow:
          drawColor = ColorRGBA::yellow;
          break;
      }
      CIRCLE("module:ColoredObstacleProvider:field",
             obs.centerOnField.x(), obs.centerOnField.y(),
             obs.radius, 20, Drawings::solidPen, drawColor,
             Drawings::solidBrush, drawColor);
    }
  }

  // Print detection summary every ~1s for calibration
  if(theFrameInfo.time % 1000 < 30)
  {
    int nRed = 0, nBlue = 0, nYellow = 0;
    for(const auto& obs : coloredObstaclesPercept.obstacles)
    {
      switch(obs.color)
      {
        case ColoredObstaclesPercept::Color::red:    ++nRed;    break;
        case ColoredObstaclesPercept::Color::blue:   ++nBlue;   break;
        case ColoredObstaclesPercept::Color::yellow: ++nYellow; break;
      }
    }
    OUTPUT_TEXT("ColoredObstacleProvider: R=" << nRed
                << " B=" << nBlue << " Y=" << nYellow
                << " total=" << static_cast<unsigned>(coloredObstaclesPercept.obstacles.size()));
  }
}
