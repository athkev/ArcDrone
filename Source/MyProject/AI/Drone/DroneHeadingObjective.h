#pragma once

#include "CoreMinimal.h"

class ADronePawn;

/**
 * Shared RL navigation-heading semantics for observations and rewards (world XY plane).
 *  - explicit look-at                         → face the look-at point (XY)
 *  - no look-at, XY distance > HoldRadius     → face the navigation target (XY)
 *  - no look-at, inside HoldRadius            → hold current heading (zero error)
 * The heading objective never depends on the drone's own velocity, so it cannot chase itself while hovering.
 */
namespace DroneHeadingObjective
{
	/** Without a look-at, the drone holds its current heading once horizontally within this radius (cm) of the target. */
	static constexpr float HoldHeadingInsideXYRadiusCm = 300.f;

	/** Minimum horizontal distance (cm) used in bearing-rate math to avoid singularities near the reference point. */
	static constexpr float MinBearingRateDistanceCm = 100.f;

	MYPROJECT_API FVector GetDesiredFacingDirectionXY(
		const ADronePawn* Drone,
		bool bHasLookAt,
		const FVector& LookAtWorld,
		const FVector& NavigationTargetWorld);

	/**
	 * Yaw rate (deg/s, +CCW about world Z / UE yaw-positive) at which the desired heading direction rotates,
	 * from the relative velocity between the heading reference point (look-at or nav target) and the drone.
	 * Returns 0 while holding heading.
	 */
	MYPROJECT_API float GetDesiredHeadingRateDegPerSec(
		const ADronePawn* Drone,
		const FVector& DroneVelocityWorld,
		bool bHasLookAt,
		const FVector& LookAtWorld,
		const FVector& LookAtVelocityWorld,
		const FVector& NavigationTargetWorld,
		const FVector& NavigationTargetVelocityWorld);

	/** World-space XY unit vector along pawn forward (projection); falls back if the nose is nearly vertical. */
	MYPROJECT_API FVector GetActorForwardDirectionXY(const ADronePawn* Drone);

	/** Degrees in [0, 180]: angle between GetActorForwardDirectionXY and DesiredLookDirXY (both unit vectors in XY). */
	MYPROJECT_API float GetHorizontalFacingErrorDegrees(const ADronePawn* Drone, const FVector& DesiredLookDirXY);

	/** Signed radians in (-PI, PI]: rotation about world +Z from actor forward (XY) to DesiredLookDirXY. */
	MYPROJECT_API float GetSignedHorizontalFacingErrorRadians(const ADronePawn* Drone, const FVector& DesiredLookDirXY);
}
