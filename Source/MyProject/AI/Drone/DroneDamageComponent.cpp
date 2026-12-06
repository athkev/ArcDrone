#include "DroneDamageComponent.h"
#include "ThrusterComponent.h"
#include "GameFramework/Actor.h"

UDroneDamageComponent::UDroneDamageComponent()
{
    PrimaryComponentTick.bCanEverTick = false;
}

void UDroneDamageComponent::NotifyHit(float DamageAmount, const FVector& HitLocation)
{
    // INTENTIONALLY DISABLED.
    // Thruster HP is only reduced by deliberate weapon fire (ApplyPointDamage → ADronePawn::TakeDamage).
    // Routing physics collision impacts through the thruster damage system caused drones to
    // lose thrust on any obstacle or inter-drone collision, making them fall to the ground.
    // Do NOT re-enable this path — collision should never deplete thruster health.
}