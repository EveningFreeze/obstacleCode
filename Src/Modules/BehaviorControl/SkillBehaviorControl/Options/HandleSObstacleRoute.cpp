/**
 * @file HandleSObstacleRoute.cpp
 *
 * S-curve obstacle course navigation for colored cylinder challenge.
 *
 * Strategy:
 *   - Fixed S-curve waypoints as the baseline path.
 *   - Colored obstacle detection is used for **X-coordinate** adjustment
 *     (so the robot knows when it has passed an obstacle) and for **local
 *     proximity push** (emergency avoidance).
 *   - Waypoint lateral offsets are **fixed ±safeMargin from track centerline
 *     (Y=0)** and are NOT affected by detected obstacle Y, because the
 *     projection from image to field coordinates is unreliable under varying
 *     lighting / camera calibration.
 *   - Walking uses direct MotionRequest::walkToPose with EMPTY
 *     obstacleAvoidance (no PathPlanner, no rerouting) so the robot follows
 *     the waypoints exactly.
 *   - The robot faces toward each waypoint for natural forward walking,
 *     rather than attempting diagonal/crab walking.
 *   - Local proximity avoidance pushes the target away if an obstacle gets
 *     too close.
 *   - Boundary monitoring (Y-coordinate + field lines) prevents edge crossing.
 *   - Each navigation state has a timeout to prevent getting stuck.
 *
 * Coordinate system (B-Human standard):
 *   Origin: robot starting position at center of start line
 *   X: forward (toward finish line, +6000mm)
 *   Y: left (+Y is robot's left)
 *   Track width: Y in [-1000, 1000]mm
 *
 * Waypoints (computed from fixed obstacle centres at Y=0):
 *   Target1 = (obs1X, +safeMargin) — left of obstacle 1
 *   Target2 = (obs2X, -safeMargin) — right of obstacle 2
 *   Target3 = (obs3X, +safeMargin) — left of obstacle 3
 *   Target4 = (6200, 0) — sprint to finish
 */

#include "SkillBehaviorControl.h"
#include "Tools/BehaviorControl/WalkSpeedConversion.h"
#include <cmath>

option((SkillBehaviorControl) HandleSObstacleRoute,

       /* ---------- tunable parameters ---------- */
       defs((int)(540000) globalTimeoutMs,

            /* S-curve geometry */
            (float)(400.f) safeMargin,              /**< Fixed lateral offset from Y=0 (mm) */
            (float)(250.f) arriveThreshold,          /**< Distance to waypoint to consider "arrived" (mm) */
            (float)(300.f) passObstacleXMargin,      /**< X past obstacle centre to consider "passed" (mm) */

            /* Waypoint X positions (fallback, mm) */
            (float)(1500.f) obsDefaultX1,
            (float)(3000.f) obsDefaultX2,
            (float)(4500.f) obsDefaultX3,

            /* Initial alignment */
            (int)(1500) alignAtStartMs,               /**< Time to stand still before starting (ms) */

            /* Head scanning */
            (Angle)(70_deg) scanPanRange,             /**< Half-range of head pan during scanning */
            (Angle)(20_deg) scanTiltAngle,            /**< Downward tilt for lower camera */
            (float)(0.003f) scanFrequency,            /**< Head oscillation frequency (rad/ms) */

            /* Edge safety */
            (float)(750.f) edgeThreshold,             /**< |robot Y| above this triggers CorrectPosition */
            (float)(200.f) lineBoundaryMargin,        /**< Distance to white line that triggers correction (mm) */
            (float)(300.f) correctionStepY,           /**< Y correction magnitude per recovery step (mm) */
            (float)(200.f) correctionStepX,           /**< X advance during recovery (mm) */

            /* Local obstacle proximity avoidance */
            (float)(500.f) dangerDist,                /**< Obstacle within this distance triggers push (mm) */
            (float)(250.f) maxPush,                   /**< Maximum lateral push strength (mm) */

            /* State timeout to prevent getting stuck */
            (int)(15000) stateTimeout,                /**< Max time per navigation state (ms) */
            (int)(8000) sprintTimeout),               /**< Max time for sprint state (ms) */

       /* ---------- persistent state ---------- */
       vars((unsigned)(0) routeStartTime,
            (Pose2f)() routeStartPose,
            (bool)(false) frameLocked,

            /* Obstacle X positions in route frame (updated from detection) */
            (float)(1500.f) obsX1,
            (float)(3000.f) obsX2,
            (float)(4500.f) obsX3,

            /* Current navigation target (field frame) */
            (Vector2f)(Vector2f::Zero()) currentTarget,

            /* Edge recovery */
            (bool)(false) wasInBoundaryRecover,
            (int)(0) targetStateAfterRecover,

            /* State entry timestamps for timeout */
            (unsigned)(0) stateEntryTime))
{
  /* ========================================================================
   * Helper: update an obstacle's X position from ColoredObstaclesPercept.
   * Only the X coordinate is updated; Y is always treated as 0 (track centre).
   * ======================================================================== */
  const auto updateObsX = [&](float& outX, float expectedX, float searchRadiusX)
  {
    if(!frameLocked)
      return;

    for(const auto& obs : theColoredObstaclesPercept.obstacles)
    {
      const Vector2f routePos = routeStartPose.inverse()
                                * (theRobotPose * obs.centerOnField);
      if(std::abs(routePos.x() - expectedX) > searchRadiusX)
        continue;
      if(std::abs(routePos.y()) > safeMargin + 300.f)
        continue;
      outX = routePos.x();
      return;
    }
  };

  /* ========================================================================
   * Helper: compute the walk target from an obstacle X position.
   * Lateral offset is ALWAYS ±safeMargin from Y=0 (track centre).
   * lateralSign: +1 = pass on left, -1 = pass on right
   * ======================================================================== */
  const auto computeTarget = [&](float obsX, float lateralSign) -> Vector2f
  {
    return routeStartPose * Vector2f(obsX, lateralSign * safeMargin);
  };

  /* ========================================================================
   * Helper: issue a single walkToPose MotionRequest.
   * No PathPlanner — direct walking along waypoints.
   * The robot faces toward the waypoint for natural forward walking.
   * Local proximity avoidance pushes the target slightly away from nearby
   * obstacles without rerouting.
   * ======================================================================== */
  const auto walkToTarget = [&](const Vector2f& fieldTarget, float speedX = 0.5f)
  {
    Vector2f adjustedTarget = fieldTarget;

    /* Local proximity push: if a coloured obstacle is too close ahead,
     * shift the target laterally away from it. */
    for(const auto& obs : theColoredObstaclesPercept.obstacles)
    {
      const Vector2f& rel = obs.centerOnField;
      if(rel.x() > 0.f && rel.norm() < dangerDist)
      {
        const float push = (dangerDist - rel.norm()) / dangerDist * maxPush;
        /* Obstacle on left (+Y) → push target right (-Y) and vice versa */
        adjustedTarget.y() += rel.y() > 0.f ? -push : push;
      }
    }

    /* Compute relative target in robot frame.
     * Set the target rotation so the robot faces toward the waypoint,
     * which enables natural forward walking instead of unstable crab-walking. */
    const Vector2f rel = theRobotPose.inverse() * adjustedTarget;
    const Angle heading = std::atan2(rel.y(), rel.x());
    const Pose2f relTarget(heading, rel.x(), rel.y());

    const Pose2f speed = {0.3f, speedX, 0.5f};
    const Pose2f walkingSpeedRatio =
      WalkSpeedConversion::convertSpeedRatio(ReduceWalkSpeedType::normal,
                                              speed, relTarget,
                                              theFrameInfo, theGameState,
                                              theFieldBall,
                                              theWalkingEngineOutput);

    theMotionRequest.motion = MotionRequest::walkToPose;
    theMotionRequest.walkTarget = relTarget;
    theMotionRequest.walkSpeed = walkingSpeedRatio;
    /* keepTargetRotation = true: robot actively turns to face the waypoint */
    theMotionRequest.keepTargetRotation = true;
    /* EMPTY obstacle avoidance — direct walking along the waypoints */
    theMotionRequest.obstacleAvoidance = MotionRequest::ObstacleAvoidance();
    theMotionRequest.energySavingWalk = false;
    theMotionRequest.targetOfInterest.reset();
    theMotionRequest.sideWalkingRequest = SideWalkingRequest::allowed;
    theLibCheck.inc(LibCheck::motionRequest);
  };

  /* ========================================================================
   * Helper: continuously sweep the head to detect obstacles while walking.
   * The tilt is now adjustable so we can scan nearer or farther.
   * ======================================================================== */
  const auto scanHead = [&]()
  {
    const Angle pan =
      std::sin(static_cast<float>(theFrameInfo.time) * scanFrequency)
      * scanPanRange;
    LookAtAngles({.pan = pan,
                  .tilt = scanTiltAngle,
                  .speed = 80_deg,
                  .camera = HeadMotionRequest::lowerCamera});
  };

  /* ========================================================================
   * Helper: determine whether the robot is too close to an edge.
   * ======================================================================== */
  const auto needsCorrection = [&]() -> bool
  {
    if(std::abs(theRobotPose.translation.y()) > edgeThreshold)
      return true;
    for(const auto& line : theFieldLines.lines)
    {
      const Vector2f dir = (line.last - line.first).normalized();
      const float segLen = (line.last - line.first).norm();
      float t = (-line.first).dot(dir);
      t = std::max(0.f, std::min(t, segLen));
      if((line.first + t * dir).norm() < lineBoundaryMargin)
        return true;
    }
    return false;
  };

  /* ========================================================================
   * Helper: compute a recovery target that steers the robot toward centre.
   * ======================================================================== */
  const auto recoveryTarget = [&]() -> Vector2f
  {
    const float y = theRobotPose.translation.y();
    const float targetY = y > 0.f ? y - correctionStepY : y + correctionStepY;
    return Vector2f(theRobotPose.translation.x() + correctionStepX, targetY);
  };

  /* ========================================================================
   * Helper: check whether the robot has arrived at the current waypoint
   * or has passed the obstacle's X coordinate.
   * ======================================================================== */
  const auto hasArrived = [&](const Vector2f& targetField, float obsX) -> bool
  {
    const Vector2f rel = theRobotPose.inverse() * targetField;
    if(rel.squaredNorm() < sqr(arriveThreshold))
      return true;
    const Vector2f robotInRoute =
      routeStartPose.inverse() * theRobotPose.translation;
    if(robotInRoute.x() > obsX + passObstacleXMargin)
      return true;
    return false;
  };

  /* ========================================================================
   * Helper: check if the current state has timed out.
   * ======================================================================== */
  const auto hasTimedOut = [&](int timeout) -> bool
  {
    return stateEntryTime != 0
           && theFrameInfo.getTimeSince(stateEntryTime) > timeout;
  };

  /* ========================================================================
   * common_transition — runs every tick regardless of current state.
   * ======================================================================== */
  common_transition
  {
    if(!theGameState.isPlaying())
    {
      routeStartTime = 0;
      frameLocked = false;
      goto waitForPlaying;
    }
    if(routeStartTime != 0
       && theFrameInfo.getTimeSince(routeStartTime) > globalTimeoutMs)
      goto done;
  }

  /* ========================================================================
   * waitForPlaying — Stand upright until the referee signals playing.
   * ======================================================================== */
  initial_state(waitForPlaying)
  {
    transition
    {
      if(theGameState.isPlaying())
        goto searchAndAlign;
    }
    action
    {
      Stand({.high = true});
      LookActive();
    }
  }

  /* ========================================================================
   * searchAndAlign — Stand still briefly, lock the route frame, then start.
   * Robot also looks at expected obstacle positions before walking.
   * ======================================================================== */
  state(searchAndAlign)
  {
    transition
    {
      if(!theGameState.isPlaying())
        goto waitForPlaying;
      if(state_time > alignAtStartMs)
      {
        routeStartPose = theRobotPose;
        routeStartTime = theFrameInfo.time;
        frameLocked = true;

        /* Initialise obstacle X positions with fallback defaults */
        obsX1 = obsDefaultX1;
        obsX2 = obsDefaultX2;
        obsX3 = obsDefaultX3;

        stateEntryTime = theFrameInfo.time;
        goto passLeftOfFirst;
      }
    }
    action
    {
      Stand({.high = true});
      scanHead();
    }
  }

  /* ========================================================================
   * passLeftOfFirst — Walk to the left side of obstacle 1.
   * Target: (obsX1, +safeMargin)  — fixed Y = +safeMargin
   * ======================================================================== */
  state(passLeftOfFirst)
  {
    transition
    {
      if(!theGameState.isPlaying()) goto waitForPlaying;
      if(needsCorrection() && !wasInBoundaryRecover)
      {
        wasInBoundaryRecover = true;
        targetStateAfterRecover = 1;
        stateEntryTime = theFrameInfo.time;
        goto correctPosition;
      }

      updateObsX(obsX1, obsDefaultX1, 1200.f);
      currentTarget = computeTarget(obsX1, 1.f); /* +1 = +safeMargin (left) */

      if(hasArrived(currentTarget, obsX1)
         || hasTimedOut(stateTimeout))
      {
        stateEntryTime = theFrameInfo.time;
        goto passRightOfSecond;
      }
    }
    action
    {
      updateObsX(obsX1, obsDefaultX1, 1200.f);
      currentTarget = computeTarget(obsX1, 1.f);
      walkToTarget(currentTarget);
      scanHead();
    }
  }

  /* ========================================================================
   * passRightOfSecond — Walk to the right side of obstacle 2.
   * Target: (obsX2, -safeMargin)  — fixed Y = -safeMargin
   * ======================================================================== */
  state(passRightOfSecond)
  {
    transition
    {
      if(!theGameState.isPlaying()) goto waitForPlaying;
      if(needsCorrection() && !wasInBoundaryRecover)
      {
        wasInBoundaryRecover = true;
        targetStateAfterRecover = 2;
        stateEntryTime = theFrameInfo.time;
        goto correctPosition;
      }

      updateObsX(obsX2, obsDefaultX2, 1200.f);
      currentTarget = computeTarget(obsX2, -1.f); /* -1 = -safeMargin (right) */

      if(hasArrived(currentTarget, obsX2)
         || hasTimedOut(stateTimeout))
      {
        stateEntryTime = theFrameInfo.time;
        goto passLeftOfThird;
      }
    }
    action
    {
      updateObsX(obsX2, obsDefaultX2, 1200.f);
      currentTarget = computeTarget(obsX2, -1.f);
      walkToTarget(currentTarget);
      scanHead();
    }
  }

  /* ========================================================================
   * passLeftOfThird — Walk to the left side of obstacle 3.
   * Target: (obsX3, +safeMargin)  — fixed Y = +safeMargin
   * ======================================================================== */
  state(passLeftOfThird)
  {
    transition
    {
      if(!theGameState.isPlaying()) goto waitForPlaying;
      if(needsCorrection() && !wasInBoundaryRecover)
      {
        wasInBoundaryRecover = true;
        targetStateAfterRecover = 3;
        stateEntryTime = theFrameInfo.time;
        goto correctPosition;
      }

      updateObsX(obsX3, obsDefaultX3, 1200.f);
      currentTarget = computeTarget(obsX3, 1.f); /* +1 = +safeMargin (left) */

      if(hasArrived(currentTarget, obsX3)
         || hasTimedOut(stateTimeout))
      {
        stateEntryTime = theFrameInfo.time;
        goto sprintToFinish;
      }
    }
    action
    {
      updateObsX(obsX3, obsDefaultX3, 1200.f);
      currentTarget = computeTarget(obsX3, 1.f);
      walkToTarget(currentTarget);
      scanHead();
    }
  }

  /* ========================================================================
   * sprintToFinish — Full-speed straight run to the finish line.
   * Target: (6200, 0).
   * Stops when the robot's estimated X > 6000 mm.
   * ======================================================================== */
  state(sprintToFinish)
  {
    transition
    {
      if(!theGameState.isPlaying()) goto waitForPlaying;
      if(needsCorrection() && !wasInBoundaryRecover)
      {
        wasInBoundaryRecover = true;
        targetStateAfterRecover = 4;
        stateEntryTime = theFrameInfo.time;
        goto correctPosition;
      }

      currentTarget = routeStartPose * Vector2f(6200.f, 0.f);

      const Vector2f robotInRoute =
        routeStartPose.inverse() * theRobotPose.translation;
      if(robotInRoute.x() > 6000.f
         || hasTimedOut(sprintTimeout))
        goto done;
    }
    action
    {
      currentTarget = routeStartPose * Vector2f(6200.f, 0.f);
      walkToTarget(currentTarget, 0.7f);
      scanHead();
    }
  }

  /* ========================================================================
   * correctPosition — Edge recovery: steer toward track centre.
   * ======================================================================== */
  state(correctPosition)
  {
    transition
    {
      if(!needsCorrection() || state_time > 3000)
      {
        wasInBoundaryRecover = false;
        stateEntryTime = theFrameInfo.time;
        if(targetStateAfterRecover <= 1)
          goto passLeftOfFirst;
        else if(targetStateAfterRecover == 2)
          goto passRightOfSecond;
        else if(targetStateAfterRecover == 3)
          goto passLeftOfThird;
        else
          goto sprintToFinish;
      }
    }
    action
    {
      walkToTarget(recoveryTarget(), 0.3f);
      scanHead();
    }
  }

  /* ========================================================================
   * done — Finished. Stand at end position.
   * ======================================================================== */
  target_state(done)
  {
    action
    {
      Stand({.high = true});
      LookForward();
    }
  }
}
