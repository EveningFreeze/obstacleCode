/**
 * @file ColoredObstaclesPercept.h
 *
 * Declaration of a struct that represents detected colored obstacle cylinders
 * (red, blue, yellow) for the obstacle course challenge.
 *
 * @author Generated
 */

#pragma once

#include "Streaming/AutoStreamable.h"
#include "Streaming/Enum.h"
#include "Math/Eigen.h"
#include <vector>

/**
 * @struct ColoredObstaclesPercept
 * A struct that contains a list of detected colored obstacles
 */
STREAMABLE(ColoredObstaclesPercept,
{
  ENUM(Color,
  {,
    red,
    blue,
    yellow,
  });

  STREAMABLE(Obstacle,
  {,
    (Vector2f)(Vector2f::Zero()) centerOnField, /**< Position on the field relative to the robot (in mm) */
    (Vector2f)(Vector2f::Zero()) centerInImage, /**< Pixel coordinates of the bottom center of the blob */
    (Color)(Color::red) color,                  /**< Detected color */
    (float)(0.f) confidence,                    /**< Detection confidence [0, 1] */
    (float)(150.f) radius,                      /**< Obstacle radius in mm (cylinder: 0.3m diameter) */
  });

  void draw() const,

  (std::vector<Obstacle>) obstacles, /**< The detected colored obstacles */
});
