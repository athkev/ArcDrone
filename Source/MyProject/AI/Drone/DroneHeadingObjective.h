#pragma once

#include "CoreMinimal.h"

class ADronePawn;

/**
 * Shared RL navigation-heading semantics for observations and rewards (world XY plane).
 * explicit look-at → toward look-at in XY; else if |Vxy| > threshold → velocity;
 * else toward NavigationTargetWorld in XY; else actor forward projected to XY.
 */
namespace DroneHeadingObjective
{
	/** Minimum horizontal speed (cm/s) before velocity is preferred over navigation target when there is no look-at. */
	static constexpr float MinHorizontalSpeedCmForVelocityHeading = 300.f;

	MYPROJECT_API FVector GetDesiredFacingDirectionXY(
		const ADronePawn* Drone,
		bool bHasLookAt,
		const FVector& LookAtWorld,
		const FVector& NavigationTargetWorld);

	/** World-space XY unit vector along pawn forward (projection); falls back if the nose is nearly vertical. */
	MYPROJECT_API FVector GetActorForwardDirectionXY(const ADronePawn* Drone);

	/** Degrees in [0, 180]: angle between GetActorForwardDirectionXY and DesiredLookDirXY (both unit vectors in XY). */
	MYPROJECT_API float GetHorizontalFacingErrorDegrees(const ADronePawn* Drone, const FVector& DesiredLookDirXY);
}
