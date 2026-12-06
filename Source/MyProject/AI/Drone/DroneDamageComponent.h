#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "DroneDamageComponent.generated.h"

UCLASS(ClassGroup=(Custom), meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UDroneDamageComponent : public UActorComponent
{
    GENERATED_BODY()

public:
    UDroneDamageComponent();

    /** Called when the owning pawn receives a hit */
    void NotifyHit(float DamageAmount, const FVector& HitLocation);
};