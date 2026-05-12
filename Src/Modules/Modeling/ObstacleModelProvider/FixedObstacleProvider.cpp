/**
 * @file FixedObstacleProvider.cpp
 *
 * Implementation of a module that places fixed obstacles into the obstacle model.
 *
 * @author Moritz Oppermann
 */

#include "FixedObstacleProvider.h"
#include "Debugging/Annotation.h"
#include "Debugging/DebugDrawings.h"
#include "Representations/Communication/TeamData.h"
#include "Tools/Math/Transformation.h"

MAKE_MODULE(FixedObstacleProvider);

void FixedObstacleProvider::update(ObstacleModel& obstacleModel)
{
  obstacleModel.obstacles.clear();

  // Fixed obstacles from configuration (e.g. from FieldDimensions)
  for (auto& obstacleLocation : fixedObstacleLocations)
  {
    Obstacle ob = Obstacle();
    ob.covariance = cov;
    ob.center = theRobotPose.inverse() * obstacleLocation;
    ob.setLeftRight(theRobotDimensions.robotDepth);
    ob.type = Obstacle::Type::opponent;
    obstacleModel.obstacles.emplace_back(ob);
  }

  // Colored obstacles detected by ColoredObstacleProvider
  for(const auto& coloredObs : theColoredObstaclesPercept.obstacles)
  {
    Obstacle ob = Obstacle();
    // Scale covariance by inverse confidence (lower confidence = higher uncertainty)
    const float scale = std::max(1.f, 2.f - coloredObs.confidence);
    ob.covariance = cov * scale;
    ob.center = coloredObs.centerOnField;
    ob.setLeftRight(coloredObs.radius);
    ob.type = Obstacle::Type::unknown;
    obstacleModel.obstacles.emplace_back(ob);
  }
}
