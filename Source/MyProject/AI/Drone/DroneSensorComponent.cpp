#include "DroneSensorComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"

bool UDroneSensorComponent::GetClosestProximityHit(FHitResult& OutHit) const
{
    UWorld* World = GetWorld();
    if (!World)
    {
        return false;
    }

    const FVector  Origin = GetComponentLocation();
    const FRotator Rot    = GetComponentRotation();

    FCollisionObjectQueryParams ObjectParams;
    ObjectParams.AddObjectTypesToQuery(ECC_WorldStatic);
    ObjectParams.AddObjectTypesToQuery(ECC_WorldDynamic);
    ObjectParams.AddObjectTypesToQuery(ECC_PhysicsBody);
    ObjectParams.AddObjectTypesToQuery(ECC_Pawn);

    FCollisionQueryParams QueryParams;
    if (AActor* Owner = GetOwner())
    {
        QueryParams.AddIgnoredActor(Owner);
    }

    bool bFound = false;
    float BestDistSq = BIG_NUMBER;
    FHitResult BestHit;

    for (const FVector& Dir : Directions)
    {
        const FVector WorldDir = Rot.RotateVector(Dir).GetSafeNormal();
        const FVector End      = Origin + WorldDir * Range;

        FHitResult Hit;
        const bool bHit = World->LineTraceSingleByObjectType(Hit, Origin, End, ObjectParams, QueryParams);
        if (!bHit)
        {
            continue;
        }

        const float DistSq = FVector::DistSquared(Origin, Hit.ImpactPoint);
        if (!bFound || DistSq < BestDistSq)
        {
            bFound = true;
            BestDistSq = DistSq;
            BestHit    = Hit;
        }
    }

    if (bFound)
    {
        OutHit = BestHit;
    }
    return bFound;
}

UDroneSensorComponent::UDroneSensorComponent()
{
    // USceneComponent — has a real world transform inherited from parent attachment.
    // Tick is needed to self-draw debug lines every frame when bDrawDebugLines is true.
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.bStartWithTickEnabled = true;

    // --- 6 Primary Axes ---
    Directions.Add(FVector( 1, 0, 0));   // Forward
    Directions.Add(FVector(-1, 0, 0));   // Back
    Directions.Add(FVector( 0, 1, 0));   // Right
    Directions.Add(FVector( 0,-1, 0));   // Left
    Directions.Add(FVector( 0, 0, 1));   // Up
    Directions.Add(FVector( 0, 0,-1));   // Down

    // --- 6 Face-Diagonal Rays (45 deg, one per axis-plane pair) ---
    // Eliminates the diagonal blind spot where a 45-degree pillar approach
    // would not register on any primary axis ray until contact.
    Directions.Add(FVector( 1, 1, 0).GetSafeNormal());  // Forward-Right  (XY+)
    Directions.Add(FVector( 1,-1, 0).GetSafeNormal());  // Forward-Left   (XY-)
    Directions.Add(FVector( 1, 0, 1).GetSafeNormal());  // Forward-Up     (XZ+)
    Directions.Add(FVector( 1, 0,-1).GetSafeNormal());  // Forward-Down   (XZ-)
    Directions.Add(FVector( 0, 1, 1).GetSafeNormal());  // Right-Up       (YZ+)
    Directions.Add(FVector( 0, 1,-1).GetSafeNormal());  // Right-Down     (YZ-)

    // --- 4 Diagonal-Downward Rays (Corner downward spots) ---
    Directions.Add(FVector( 1, 1,-1).GetSafeNormal());  // Forward-Right-Down
    Directions.Add(FVector( 1,-1,-1).GetSafeNormal());  // Forward-Left-Down
    Directions.Add(FVector(-1, 1,-1).GetSafeNormal());  // Backward-Right-Down
    Directions.Add(FVector(-1,-1,-1).GetSafeNormal());  // Backward-Left-Down
    // NOTE: Directions.Num() == 16. GetProximityReadings appends a 17th slot
    //       (aggregate max) so the neural network has a combined worst-case scalar.
}

void UDroneSensorComponent::GetProximityReadings(TArray<float>& OutReadings) const
{
    OutReadings.Empty();
    UWorld* World = GetWorld();
    if (!World) return;

    // Use the component's own world transform — always in sync with the physics body
    // because USceneComponent inherits transform from its parent (DroneBody mesh).
    const FVector    Origin  = GetComponentLocation();
    const FRotator   Rot     = GetComponentRotation();

    FHitResult Hit;

    // Explicitly select object types to hit.
    // ECC_Pawn        — other drones (so they avoid each other mid-flight)
    // ECC_PhysicsBody — obstacle pillars spawned by DroneObstacleSpawner
    // ECC_WorldStatic / ECC_WorldDynamic — walls and level geometry
    FCollisionObjectQueryParams ObjectParams;
    ObjectParams.AddObjectTypesToQuery(ECC_WorldStatic);
    ObjectParams.AddObjectTypesToQuery(ECC_WorldDynamic);
    ObjectParams.AddObjectTypesToQuery(ECC_PhysicsBody);
    ObjectParams.AddObjectTypesToQuery(ECC_Pawn);

    FCollisionQueryParams QueryParams;
    if (AActor* Owner = GetOwner()) { QueryParams.AddIgnoredActor(Owner); }

    float WorstCaseDensity = 0.f;

    // Fire all 12 directional rays (6 axes + 6 face diagonals)
    for (const FVector& dir : Directions)
    {
        const FVector WorldDir = Rot.RotateVector(dir);
        const FVector End      = Origin + WorldDir.GetSafeNormal() * Range;
        const bool bHit        = World->LineTraceSingleByObjectType(Hit, Origin, End, ObjectParams, QueryParams);
        const float mappedDist = bHit ? FMath::Clamp((Hit.Distance - DroneRadius) / FMath::Max(0.1f, Range - DroneRadius), 0.0f, 1.0f) : 1.f;
        // Cubic density: 0 = clear, 1 = contact. Sharpened to prevent maxing out early.
        const float signalDensity = bHit ? FMath::Pow(1.0f - mappedDist, 3.0f) : 0.0f;
        OutReadings.Add(signalDensity);
        WorstCaseDensity = FMath::Max(WorstCaseDensity, signalDensity);
#if WITH_EDITOR
        // Secondary draw — fires during training-manager steps.
        // Primary every-frame draw is in TickComponent below.
        if (bDrawDebugLines)
        {
            DrawDebugLine(World, Origin, End, bHit ? FColor::Red : FColor::Green, false, 0.05f);
        }
#endif
    }

    // Slot 17 (index 16): aggregate worst-case scalar.
    OutReadings.Add(WorstCaseDensity);
}

void UDroneSensorComponent::TickComponent(
    float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

    // Only fire raycasts + draw when debug lines are enabled.
    // Cost is zero when flag is off (no branches entered).
    if (!bDrawDebugLines) return;

    UWorld* World = GetWorld();
    if (!World) return;

    // Read directly from the component's own physics-inherited world transform.
    const FVector  Origin = GetComponentLocation();
    const FRotator Rot    = GetComponentRotation();

    FCollisionObjectQueryParams ObjectParams;
    ObjectParams.AddObjectTypesToQuery(ECC_WorldStatic);
    ObjectParams.AddObjectTypesToQuery(ECC_WorldDynamic);
    ObjectParams.AddObjectTypesToQuery(ECC_PhysicsBody);
    ObjectParams.AddObjectTypesToQuery(ECC_Pawn);

    FCollisionQueryParams QueryParams;
    if (AActor* Owner = GetOwner()) { QueryParams.AddIgnoredActor(Owner); }

    FHitResult Hit;
    for (const FVector& Dir : Directions)
    {
        const FVector WorldDir = Rot.RotateVector(Dir);
        const FVector End      = Origin + WorldDir.GetSafeNormal() * Range;
        const bool    bHit     = World->LineTraceSingleByObjectType(Hit, Origin, End, ObjectParams, QueryParams);

        // Green = clear, Yellow = detected but distant, Red = close/contact
        FColor Color = FColor::Green;
        if (bHit)
        {
            const float mappedDist = FMath::Clamp((Hit.Distance - DroneRadius) / FMath::Max(0.1f, Range - DroneRadius), 0.0f, 1.0f);
            const float Density = FMath::Pow(1.0f - mappedDist, 3.0f);
            Color = (Density > 0.5f) ? FColor::Red : FColor::Yellow;
        }

        // LifeTime=-1 draws for exactly one frame (overwritten next tick)
        DrawDebugLine(World, Origin, End, Color, false, -1.f, 0, 1.5f);

        if (bHit)
        {
            DrawDebugSphere(World, Hit.ImpactPoint, 8.f, 6, FColor::Red, false, -1.f, 0, 1.f);
        }
    }
}