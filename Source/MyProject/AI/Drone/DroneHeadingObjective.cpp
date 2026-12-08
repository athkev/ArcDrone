#include "DroneHeadingObjective.h"
#include "DronePawn.h"
#include "Components/PrimitiveComponent.h"

namespace DroneHeadingObjective
{
	FVector GetDesiredFacingDirectionXY(
		const ADronePawn* Drone,
		bool bHasLookAt,
		const FVector& LookAtWorld,
		const FVector& NavigationTargetWorld)
	{
		if (Drone && bHasLookAt)
		{
			const FVector Loc = Drone->GetActorLocation();
			FVector ToLook(LookAtWorld.X - Loc.X, LookAtWorld.Y - Loc.Y, 0.f);
			if (!ToLook.IsNearlyZero())
			{
				return ToLook.GetSafeNormal();
			}
		}

		FVector VelXY = FVector::ZeroVector;
		if (Drone)
		{
			if (UPrimitiveComponent* PhysBody = const_cast<UPrimitiveComponent*>(Drone->GetPhysicsBody()))
			{
				const FVector V = PhysBody->GetPhysicsLinearVelocity();
				VelXY = FVector(V.X, V.Y, 0.f);
			}
		}

		const float MinSq = MinHorizontalSpeedCmForVelocityHeading * MinHorizontalSpeedCmForVelocityHeading;
		if (VelXY.SizeSquared() > MinSq)
		{
			return VelXY.GetSafeNormal();
		}

		if (Drone)
		{
			const FVector Loc = Drone->GetActorLocation();
			FVector ToNav(NavigationTargetWorld.X - Loc.X, NavigationTargetWorld.Y - Loc.Y, 0.f);
			if (!ToNav.IsNearlyZero())
			{
				return ToNav.GetSafeNormal();
			}
		}

		return GetActorForwardDirectionXY(Drone);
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
		const FVector Fxy = GetActorForwardDirectionXY(Drone);
		FVector D = DesiredLookDirXY;
		D.Z = 0.f;
		if (!D.IsNearlyZero(1e-3f))
		{
			D.Normalize();
		}
		else
		{
			D = FVector::ForwardVector;
		}

		const float Dot = FMath::Clamp(FVector::DotProduct(Fxy, D), -1.f, 1.f);
		return FMath::RadiansToDegrees(FMath::Acos(Dot));
	}
}
