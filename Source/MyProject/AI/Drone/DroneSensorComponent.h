#pragma once

#include "CoreMinimal.h"
#include "Engine/HitResult.h"
#include "Components/SceneComponent.h"
#include "DroneSensorComponent.generated.h"

USTRUCT(BlueprintType)
struct MYPROJECT_API FDroneSensorRaySample
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Sensors")
	FVector LocalDirection = FVector::ForwardVector;

	UPROPERTY(BlueprintReadOnly, Category = "Sensors")
	bool bHit = false;

	UPROPERTY(BlueprintReadOnly, Category = "Sensors")
	float HitDistanceCm = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Sensors")
	float NormalizedDensity = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Sensors")
	FVector HitWorldPoint = FVector::ZeroVector;
};

UCLASS(ClassGroup=(Custom), BlueprintType, Blueprintable, meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UDroneSensorComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UDroneSensorComponent();

	virtual void TickComponent(float DeltaTime, ELevelTick TickType,
		FActorComponentTickFunction* ThisTickFunction) override;

	/** Cast rays in predefined directions and return normalized densities [0,1] plus aggregate slot 16. */
	void GetProximityReadings(TArray<float>& OutReadings) const;

	/** Full per-ray telemetry for debug visualization and portfolio schematic. */
	void GetRayTelemetrySamples(TArray<FDroneSensorRaySample>& OutSamples) const;

	/** Among all Directions rays, returns the hit with smallest distance (same traces as GetProximityReadings). */
	bool GetClosestProximityHit(FHitResult& OutHit) const;

	/** Returns the effective clearance radius (cm) along a local unit direction from the calibrated physics envelope. */
	float GetDirectionalEnvelopeClearanceCm(const FVector& LocalUnitDir) const;

	const TArray<FVector>& GetDirections() const { return Directions; }

	UPROPERTY(EditAnywhere, Category="Sensors")
	float Range = 1000.f;

	/** Authoritative scalar clearance radius (cm) synced from PhysicsProfile (never from visual MeshComp->Bounds). */
	UPROPERTY(EditAnywhere, Category="Sensors")
	float DroneRadius = 200.f;

	/** Authoritative half-extents (cm) used when bUseDirectionalEnvelope is true. */
	UPROPERTY(EditAnywhere, Category="Sensors")
	FVector EnvelopeExtentsCm = FVector(120.f, 120.f, 45.f);

	/** When true, uses directional ellipsoid clearance from EnvelopeExtentsCm instead of scalar DroneRadius. */
	UPROPERTY(EditAnywhere, Category="Sensors")
	bool bUseDirectionalEnvelope = false;

	UPROPERTY(EditAnywhere, Category="Sensors")
	TArray<FVector> Directions;

	UPROPERTY(EditAnywhere, Category="Sensors|Debug")
	bool bDrawDebugLines = false;

private:
	void BuildCollisionQueryParams(FCollisionObjectQueryParams& OutObjectParams, FCollisionQueryParams& OutQueryParams) const;
	void ResolveAuthoritativeOriginAndRotation(FVector& OutOrigin, FRotator& OutRot) const;
};
