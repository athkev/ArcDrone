#include "DroneHeadingObjective.h"
#include "DronePawn.h"

namespace DroneHeadingObjective
{
	namespace
	{
		/** Resolves the world point the heading objective tracks. Returns false while holding heading. */
		bool ResolveHeadingReference(
			const ADronePawn* Drone,
			bool bHasLookAt,
			const FVector& LookAtWorld,
			const FVector& NavigationTargetWorld,
			bool& bOutUsesLookAt)
		{
			bOutUsesLookAt = false;
			if (!Drone)
			{
				return false;
			}

			const FVector Loc = Drone->GetActorLocation();
			if (bHasLookAt)
			{
				const FVector ToLook(LookAtWorld.X - Loc.X, LookAtWorld.Y - Loc.Y, 0.f);
				if (!ToLook.IsNearlyZero())
				{
					bOutUsesLookAt = true;
					return true;
				}
			}

			const FVector ToNav(NavigationTargetWorld.X - Loc.X, NavigationTargetWorld.Y - Loc.Y, 0.f);
			return ToNav.SizeSquared() > FMath::Square(HoldHeadingInsideXYRadiusCm);
		}
	}

	FVector GetDesiredFacingDirectionXY(
		const ADronePawn* Drone,
		bool bHasLookAt,
		const FVector& LookAtWorld,
		const FVector& NavigationTargetWorld)
	{
		bool bUsesLookAt = false;
		if (ResolveHeadingReference(Drone, bHasLookAt, LookAtWorld, NavigationTargetWorld, bUsesLookAt))
		{
			const FVector Loc = Drone->GetActorLocation();
			const FVector& Ref = bUsesLookAt ? LookAtWorld : NavigationTargetWorld;
			const FVector ToRef(Ref.X - Loc.X, Ref.Y - Loc.Y, 0.f);
			return ToRef.GetSafeNormal();
		}

		// Hold current heading (zero error).
		return GetActorForwardDirectionXY(Drone);
	}

	float GetDesiredHeadingRateDegPerSec(
		const ADronePawn* Drone,
		const FVector& DroneVelocityWorld,
		bool bHasLookAt,
		const FVector& LookAtWorld,
		const FVector& LookAtVelocityWorld,
		const FVector& NavigationTargetWorld,
		const FVector& NavigationTargetVelocityWorld)
	{
		bool bUsesLookAt = false;
		if (!ResolveHeadingReference(Drone, bHasLookAt, LookAtWorld, NavigationTargetWorld, bUsesLookAt))
		{
			return 0.f;
		}

		const FVector Loc = Drone->GetActorLocation();
		const FVector& RefPos = bUsesLookAt ? LookAtWorld : NavigationTargetWorld;
		const FVector& RefVel = bUsesLookAt ? LookAtVelocityWorld : NavigationTargetVelocityWorld;

		const float Rx = RefPos.X - Loc.X;
		const float Ry = RefPos.Y - Loc.Y;
		const float Vx = RefVel.X - DroneVelocityWorld.X;
		const float Vy = RefVel.Y - DroneVelocityWorld.Y;
		const float RangeSq = FMath::Max(Rx * Rx + Ry * Ry, FMath::Square(MinBearingRateDistanceCm));

		// d/dt atan2(Ry, Rx) = (Rx*Vy - Ry*Vx) / |R|^2  (positive = toward +Y = UE yaw-positive)
		const float RateRadPerSec = (Rx * Vy - Ry * Vx) / RangeSq;
		return FMath::RadiansToDegrees(RateRadPerSec);
	}

	FVector GetActorForwardDirectionXY(const ADronePawn* Drone)
	{
		if (!Drone)
		{
			return FVector::ForwardVector;
		}

		const FVector F = Drone->GetActorForwardVector();
		FVector Fxy(F.X, F.Y, 0.f);
		if (!Fxy.IsNearlyZero(1e-2f))
		{
			return Fxy.GetSafeNormal();
		}

		// Nose near vertical: use yaw-only forward so horizontal facing stays defined.
		const FRotator YawOnly(0.f, Drone->GetActorRotation().Yaw, 0.f);
		FVector FYaw = YawOnly.RotateVector(FVector::ForwardVector);
		FYaw.Z = 0.f;
		if (!FYaw.IsNearlyZero(1e-2f))
		{
			return FYaw.GetSafeNormal();
		}

		return FVector::ForwardVector;
	}

	float GetHorizontalFacingErrorDegrees(const ADronePawn* Drone, const FVector& DesiredLookDirXY)
	{
		return FMath::RadiansToDegrees(FMath::Abs(GetSignedHorizontalFacingErrorRadians(Drone, DesiredLookDirXY)));
	}

	float GetSignedHorizontalFacingErrorRadians(const ADronePawn* Drone, const FVector& DesiredLookDirXY)
	{
		const FVector Fxy = GetActorForwardDirectionXY(Drone);
		FVector D(DesiredLookDirXY.X, DesiredLookDirXY.Y, 0.f);
		if (!D.Normalize(1e-6f))
		{
			return 0.f;
		}

		const float Dot = FMath::Clamp(Fxy.X * D.X + Fxy.Y * D.Y, -1.f, 1.f);
		const float CrossZ = Fxy.X * D.Y - Fxy.Y * D.X;
		return FMath::Atan2(CrossZ, Dot);
	}
}
