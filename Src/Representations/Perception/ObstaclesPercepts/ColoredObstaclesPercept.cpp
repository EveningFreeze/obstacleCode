/**
 * @file ColoredObstaclesPercept.cpp
 *
 * Implementation of drawing for ColoredObstaclesPercept.
 */

#include "ColoredObstaclesPercept.h"
#include "Debugging/DebugDrawings.h"
#include "Debugging/DebugDrawings3D.h"

void ColoredObstaclesPercept::draw() const
{
  DECLARE_DEBUG_DRAWING("representation:ColoredObstaclesPercept:image", "drawingOnImage");
  DECLARE_DEBUG_DRAWING("representation:ColoredObstaclesPercept:field", "drawingOnField");

  for(const auto& obstacle : obstacles)
  {
    ColorRGBA drawColor = ColorRGBA::white;
    switch(obstacle.color)
    {
      case Color::red:
        drawColor = ColorRGBA::red;
        break;
      case Color::blue:
        drawColor = ColorRGBA::blue;
        break;
      case Color::yellow:
        drawColor = ColorRGBA::yellow;
        break;
    }

    CROSS("representation:ColoredObstaclesPercept:image",
          obstacle.centerInImage.x(), obstacle.centerInImage.y(),
          5, 3, Drawings::solidPen, drawColor);

    CIRCLE("representation:ColoredObstaclesPercept:field",
           obstacle.centerOnField.x(), obstacle.centerOnField.y(),
          200, 20, Drawings::solidPen, drawColor, Drawings::noBrush, drawColor);
  }
}
