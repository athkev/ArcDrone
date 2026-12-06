#include "DroneObstacleSpawner.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"

ADroneObstacleSpawner::ADroneObstacleSpawner()
{
    PrimaryActorTick.bCanEverTick = false;
    USceneComponent* Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    SetRootComponent(Root);
}

void ADroneObstacleSpawner::BeginPlay()
{
    Super::BeginPlay();
    if (bSpawnOnBeginPlay)
    {
        RespawnObstacles();
    }
}

void ADroneObstacleSpawner::RespawnObstacles()
{
    if (!PillarMesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("DroneObstacleSpawner: No PillarMesh assigned."));
        return;
    }

    // 1. Cleanup
    for (UStaticMeshComponent* Old : SpawnedPillars)
    {
        if (Old && Old->IsRegistered())
        {
            Old->DestroyComponent();
        }
    }
    SpawnedPillars.Reset();

    // 2. Seed RNG
    FRandomStream Rng;
    if (bRandomiseEachRespawn)
    {
        Rng.GenerateNewSeed();
    }
    else
    {
        Rng.Initialize(FixedSeed);
    }

    // 3. Map Spawn Cells
    const FVector GridCenter = GetActorLocation();
    TArray<FVector> SpawnCells;
    if (NumAgentsX > 0 && NumAgentsY > 0 && AgentSpacing > 0.f)
    {
        float StartX = -(NumAgentsX * AgentSpacing) / 2.f;
        float StartY = -(NumAgentsY * AgentSpacing) / 2.f;
        for (int32 cx = 0; cx < NumAgentsX; ++cx)
        {
            for (int32 cy = 0; cy < NumAgentsY; ++cy)
            {
                SpawnCells.Add(FVector(GridCenter.X + StartX + cx * AgentSpacing,
                                       GridCenter.Y + StartY + cy * AgentSpacing,
                                       GridCenter.Z));
            }
        }
    }
    // Use MaxPillarWidth for the safety check to ensure even the largest possible pillar won't clip a spawn cell
    const float CellClearDist = (MaxPillarWidth * 0.5f) + SpawnCellClearMargin;

    // 4. Rejection Sampling for Positions
    TArray<FVector> PlacedPositions;
    const int32 MaxAttempts = ObstacleCount * 10;

    for (int32 Attempt = 0; Attempt < MaxAttempts && PlacedPositions.Num() < ObstacleCount; ++Attempt)
    {
        float Angle = Rng.FRandRange(0.f, 2.f * PI);
        float Dist  = FMath::Sqrt(Rng.FRandRange(0.f, 1.f)) * GridRadius;

        FVector Candidate(GridCenter.X + Dist * FMath::Cos(Angle),
                          GridCenter.Y + Dist * FMath::Sin(Angle),
                          GridCenter.Z);

        if (FVector::Dist2D(Candidate, GridCenter) < ClearRadiusAroundCenter) continue;

        bool bHitsSpawnCell = false;
        for (const FVector& Cell : SpawnCells)
        {
            if (FVector::Dist2D(Candidate, Cell) < CellClearDist)
            {
                bHitsSpawnCell = true;
                break;
            }
        }
        if (bHitsSpawnCell) continue;

        bool bTooClose = false;
        for (const FVector& Placed : PlacedPositions)
        {
            if (FVector::Dist2D(Candidate, Placed) < MinSpacing)
            {
                bTooClose = true;
                break;
            }
        }
        if (bTooClose) continue;

        PlacedPositions.Add(Candidate);
    }

    // 5. Spawn and Randomize Scale
    const float UnitMeshSize = 100.f; 

    for (int32 i = 0; i < PlacedPositions.Num(); ++i)
    {
        FString CompName = FString::Printf(TEXT("Pillar_%d"), i);
        UStaticMeshComponent* Comp = NewObject<UStaticMeshComponent>(this, *CompName);
        Comp->SetStaticMesh(PillarMesh);
        Comp->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
        Comp->SetCollisionResponseToAllChannels(ECR_Block);

        // Randomize dimensions for this specific pillar
        float CurrentWidth  = Rng.FRandRange(MinPillarWidth,  MaxPillarWidth);
        float CurrentHeight = Rng.FRandRange(MinPillarHeight, MaxPillarHeight);

        FVector Scale(CurrentWidth / UnitMeshSize, CurrentWidth / UnitMeshSize, CurrentHeight / UnitMeshSize);
        FVector SpawnLoc = PlacedPositions[i];
        
        // Offset Z so the base remains on the floor level
        SpawnLoc.Z -= CurrentHeight * 0.5f;

        Comp->SetWorldLocation(SpawnLoc);
        Comp->SetWorldScale3D(Scale);
        Comp->RegisterComponent();
        AddInstanceComponent(Comp);

        SpawnedPillars.Add(Comp);
    }
}