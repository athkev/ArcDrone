#pragma once

#include "CoreMinimal.h"
#include "Engine/HitResult.h"
#include "Components/SceneComponent.h"
#include "DroneSensorComponent.generated.h"

UCLASS(ClassGroup=(Custom), BlueprintType, Blueprintable, meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UDroneSensorComponent : public USceneComponent
{
    GENERATED_BODY()

public:
    UDroneSensorComponent();

    virtual void TickComponent(float DeltaTime, ELevelTick TickType,
        FActorComponentTickFunction* ThisTickFunction) override;

    /** Cast rays in predefined directions and return distances normalized [0,1] */
    void GetProximityReadings(TArray<float>& OutReadings) const;

    /**
     * Among all Directions rays, returns the hit with smallest distance (same traces as GetProximityReadings).
     * @return false if no ray hit anything.
     */
    bool GetClosestProximityHit(FHitResult& OutHit) const;

    /** Returns the local-space direction array that maps 1:1 with GetProximityReadings results. */
    const TArray<FVector>& GetDirections() const { return Directions; }

    UPROPERTY(EditAnywhere, Category="Sensors")
    float Range = 1000.f;

    UPROPERTY(EditAnywhere, Category="Sensors")
    float DroneRadius = 200.f;

    UPROPERTY(EditAnywhere, Category="Sensors")
    TArray<FVector> Directions;

    UPROPERTY(EditAnywhere, Category="Sensors|Debug")
    bool bDrawDebugLines = false;
};