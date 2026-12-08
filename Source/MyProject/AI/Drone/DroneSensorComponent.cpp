#include "DroneSensorComponent.h"
#include "DronePawn.h"
#include "ThrusterComponent.h"
#include "DroneThrusterAssembly.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"

UDroneSensorComponent::UDroneSensorComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;

	// --- 6 Primary Axes ---
	Directions.Add(FVector( 1, 0, 0));   // Forward
	Directions.Add(FVector(-1, 0, 0));   // Back
	Directions.Add(FVector( 0, 1, 0));   // Right
	Directions.Add(FVector( 0,-1, 0));   // Left
	Directions.Add(FVector( 0, 0, 1));   // Up
	Directions.Add(FVector( 0, 0,-1));   // Down

	// --- 6 Face-Diagonal Rays ---
	Directions.Add(FVector( 1, 1, 0).GetSafeNormal());
	Directions.Add(FVector( 1,-1, 0).GetSafeNormal());
	Directions.Add(FVector( 1, 0, 1).GetSafeNormal());
	Directions.Add(FVector( 1, 0,-1).GetSafeNormal());
	Directions.Add(FVector( 0, 1, 1).GetSafeNormal());
	Directions.Add(FVector( 0, 1,-1).GetSafeNormal());

	// --- 4 Diagonal-Downward Rays ---
	Directions.Add(FVector( 1, 1,-1).GetSafeNormal());
	Directions.Add(FVector( 1,-1,-1).GetSafeNormal());
	Directions.Add(FVector(-1, 1,-1).GetSafeNormal());
	Directions.Add(FVector(-1,-1,-1).GetSafeNormal());
}

void UDroneSensorComponent::ResolveAuthoritativeOriginAndRotation(FVector& OutOrigin, FRotator& OutRot) const
{
	if (const ADronePawn* Drone = Cast<ADronePawn>(GetOwner()))
	{
		if (const UPrimitiveComponent* Body = Drone->GetPhysicsBody())
		{
			const FTransform BodyXform = Body->GetComponentTransform();
			OutOrigin = BodyXform.TransformPositionNoScale(GetRelativeLocation());
			OutRot = (BodyXform.GetRotation() * GetRelativeRotation().Quaternion()).Rotator();
			return;
		}
	}

	OutOrigin = GetComponentLocation();
	OutRot = GetComponentRotation();
}

void UDroneSensorComponent::BuildCollisionQueryParams(FCollisionObjectQueryParams& OutObjectParams, FCollisionQueryParams& OutQueryParams) const
{
	OutObjectParams = FCollisionObjectQueryParams();
	OutObjectParams.AddObjectTypesToQuery(ECC_WorldStatic);
	OutObjectParams.AddObjectTypesToQuery(ECC_WorldDynamic);
	OutObjectParams.AddObjectTypesToQuery(ECC_PhysicsBody);
	OutObjectParams.AddObjectTypesToQuery(ECC_Pawn);

	OutQueryParams = FCollisionQueryParams(SCENE_QUERY_STAT(DroneSensorRay), false);
	if (AActor* Owner = GetOwner())
	{
		OutQueryParams.AddIgnoredActor(Owner);

		TArray<UThrusterComponent*> Thrusters;
		Owner->GetComponents<UThrusterComponent>(Thrusters);
		for (const UThrusterComponent* Thr : Thrusters)
		{
			if (Thr && Thr->ThrusterAssemblyActor && IsValid(Thr->ThrusterAssemblyActor))
			{
				OutQueryParams.AddIgnoredActor(Thr->ThrusterAssemblyActor);
			}
		}
	}
}

float UDroneSensorComponent::GetDirectionalEnvelopeClearanceCm(const FVector& LocalUnitDir) const
{
	if (!bUseDirectionalEnvelope)
	{
		return FMath::Max(DroneRadius, 1.f);
	}

	const FVector D = LocalUnitDir.GetSafeNormal();
	const float Ex = FMath::Max(EnvelopeExtentsCm.X, 1.f);
	const float Ey = FMath::Max(EnvelopeExtentsCm.Y, 1.f);
	const float Ez = FMath::Max(EnvelopeExtentsCm.Z, 1.f);

	const float InvSq =
		FMath::Square(D.X / Ex) +
		FMath::Square(D.Y / Ey) +
		FMath::Square(D.Z / Ez);

	return (InvSq > KINDA_SMALL_NUMBER) ? FMath::InvSqrt(InvSq) : FMath::Max(DroneRadius, 1.f);
}

bool UDroneSensorComponent::GetClosestProximityHit(FHitResult& OutHit) const
{
	UWorld* World = GetWorld();
	if (!World)
	{
		return false;
	}

	FVector Origin;
	FRotator Rot;
	ResolveAuthoritativeOriginAndRotation(Origin, Rot);

	FCollisionObjectQueryParams ObjectParams;
	FCollisionQueryParams QueryParams;
	BuildCollisionQueryParams(ObjectParams, QueryParams);

	bool bFound = false;
	float BestDistSq = BIG_NUMBER;
	FHitResult BestHit;

	for (const FVector& Dir : Directions)
	{
		const FVector WorldDir = Rot.RotateVector(Dir).GetSafeNormal();
		const FVector End = Origin + WorldDir * Range;

		FHitResult Hit;
		if (!World->LineTraceSingleByObjectType(Hit, Origin, End, ObjectParams, QueryParams))
		{
			continue;
		}

		const float DistSq = FVector::DistSquared(Origin, Hit.ImpactPoint);
		if (!bFound || DistSq < BestDistSq)
		{
			bFound = true;
			BestDistSq = DistSq;
			BestHit = Hit;
		}
	}

	if (bFound)
	{
		OutHit = BestHit;
	}
	return bFound;
}

void UDroneSensorComponent::GetProximityReadings(TArray<float>& OutReadings) const
{
	OutReadings.Empty();
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	FVector Origin;
	FRotator Rot;
	ResolveAuthoritativeOriginAndRotation(Origin, Rot);

	FCollisionObjectQueryParams ObjectParams;
	FCollisionQueryParams QueryParams;
	BuildCollisionQueryParams(ObjectParams, QueryParams);

	FHitResult Hit;
	float WorstCaseDensity = 0.f;

	for (const FVector& Dir : Directions)
	{
		const FVector WorldDir = Rot.RotateVector(Dir).GetSafeNormal();
		const FVector End = Origin + WorldDir * Range;
		const bool bHit = World->LineTraceSingleByObjectType(Hit, Origin, End, ObjectParams, QueryParams);

		const float Clearance = GetDirectionalEnvelopeClearanceCm(Dir);
		const float MappedDist = bHit
			? FMath::Clamp((Hit.Distance - Clearance) / FMath::Max(0.1f, Range - Clearance), 0.0f, 1.0f)
			: 1.f;
		const float SignalDensity = bHit ? FMath::Pow(1.0f - MappedDist, 3.0f) : 0.0f;

		OutReadings.Add(SignalDensity);
		WorstCaseDensity = FMath::Max(WorstCaseDensity, SignalDensity);
	}

	// Slot 16: aggregate worst-case density scalar.
	OutReadings.Add(WorstCaseDensity);
}

void UDroneSensorComponent::GetRayTelemetrySamples(TArray<FDroneSensorRaySample>& OutSamples) const
{
	OutSamples.Reset();
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	FVector Origin;
	FRotator Rot;
	ResolveAuthoritativeOriginAndRotation(Origin, Rot);

	FCollisionObjectQueryParams ObjectParams;
	FCollisionQueryParams QueryParams;
	BuildCollisionQueryParams(ObjectParams, QueryParams);

	OutSamples.Reserve(Directions.Num());
	FHitResult Hit;
	for (const FVector& Dir : Directions)
	{
		const FVector WorldDir = Rot.RotateVector(Dir).GetSafeNormal();
		const FVector End = Origin + WorldDir * Range;
		const bool bHit = World->LineTraceSingleByObjectType(Hit, Origin, End, ObjectParams, QueryParams);
		const float Clearance = GetDirectionalEnvelopeClearanceCm(Dir);
		const float MappedDist = bHit
			? FMath::Clamp((Hit.Distance - Clearance) / FMath::Max(0.1f, Range - Clearance), 0.0f, 1.0f)
			: 1.f;

		FDroneSensorRaySample Sample;
		Sample.LocalDirection = Dir.GetSafeNormal();
		Sample.bHit = bHit;
		Sample.HitDistanceCm = bHit ? Hit.Distance : Range;
		Sample.NormalizedDensity = bHit ? FMath::Pow(1.0f - MappedDist, 3.0f) : 0.0f;
		Sample.HitWorldPoint = bHit ? Hit.ImpactPoint : End;
		OutSamples.Add(Sample);
	}
}

void UDroneSensorComponent::TickComponent(
	float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!bDrawDebugLines)
	{
		return;
	}

	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	FVector Origin;
	FRotator Rot;
	ResolveAuthoritativeOriginAndRotation(Origin, Rot);

	FCollisionObjectQueryParams ObjectParams;
	FCollisionQueryParams QueryParams;
	BuildCollisionQueryParams(ObjectParams, QueryParams);

	FHitResult Hit;
	for (const FVector& Dir : Directions)
	{
		const FVector WorldDir = Rot.RotateVector(Dir).GetSafeNormal();
		const FVector End = Origin + WorldDir * Range;
		const bool bHit = World->LineTraceSingleByObjectType(Hit, Origin, End, ObjectParams, QueryParams);

		FColor Color = FColor::Green;
		if (bHit)
		{
			const float Clearance = GetDirectionalEnvelopeClearanceCm(Dir);
			const float MappedDist = FMath::Clamp((Hit.Distance - Clearance) / FMath::Max(0.1f, Range - Clearance), 0.0f, 1.0f);
			const float Density = FMath::Pow(1.0f - MappedDist, 3.0f);
			Color = (Density > 0.5f) ? FColor::Red : FColor::Yellow;
		}

		DrawDebugLine(World, Origin, End, Color, false, -1.f, 0, 1.5f);
		if (bHit)
		{
			DrawDebugSphere(World, Hit.ImpactPoint, 8.f, 6, FColor::Red, false, -1.f, 0, 1.f);
		}
	}
}
