#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DroneObstacleSpawner.generated.h"

/**
 * ADroneObstacleSpawner
 *
 * Scatters randomized static-mesh pillars/walls around the agent grid.
 */
UCLASS()
class MYPROJECT_API ADroneObstacleSpawner : public AActor
{
    GENERATED_BODY()

public:
    ADroneObstacleSpawner();

    virtual void BeginPlay() override;

    /** Regenerate the layout with new randomized positions and scales. */
    UFUNCTION(BlueprintCallable, CallInEditor, Category = "Obstacle Spawner")
    void RespawnObstacles();

    // --- Spawner Parameters ---

    /** Static mesh used for each obstacle pillar. Must have BlockAll collision. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner")
    UStaticMesh* PillarMesh = nullptr;

    /** How many obstacle instances to scatter. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "1", ClampMax = "200"))
    int32 ObstacleCount = 30;

    /** Radius (cm) of the circular area within which obstacles are placed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "100.0"))
    float GridRadius = 2000.f;

    /** Minimum distance between any two obstacles to prevent clumping. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "50.0"))
    float MinSpacing = 300.f;

    /** Minimum distance from this actor's origin to place any obstacle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "0.0"))
    float ClearRadiusAroundCenter = 500.f;

    /** Minimum height (cm) of each pillar. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "10.0"))
    float MinPillarHeight = 300.f;

    /** Maximum height (cm) of each pillar. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "50.0"))
    float MaxPillarHeight = 600.f;

    /** Minimum XY scale (width) of each pillar in cm. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "10.0"))
    float MinPillarWidth = 60.f;

    /** Maximum XY scale (width) of each pillar in cm. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner", meta = (ClampMin = "10.0"))
    float MaxPillarWidth = 120.f;

    /** If true, calls RespawnObstacles() automatically at BeginPlay. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner")
    bool bSpawnOnBeginPlay = true;

    /** If true, layout and scales are randomized each time RespawnObstacles() is called. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner")
    bool bRandomiseEachRespawn = true;

    /** Whether bRandomiseEachRespawn is false. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner",
        meta = (EditCondition = "!bRandomiseEachRespawn"))
    int32 FixedSeed = 42;

    // --- Agent Grid Parameters ---

    /** Match DroneTrainingManager::NumAgentsX */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner|Agent Grid")
    int32 NumAgentsX = 10;

    /** Match DroneTrainingManager::NumAgentsY */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner|Agent Grid")
    int32 NumAgentsY = 10;

    /** Match DroneTrainingManager::AgentSpacing */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner|Agent Grid")
    float AgentSpacing = 1200.f;

    /** Extra clear margin (cm) around each spawn cell on top of MaxPillarWidth/2. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Obstacle Spawner|Agent Grid",
        meta = (ClampMin = "0.0"))
    float SpawnCellClearMargin = 200.f;

private:
    /** All spawned obstacle components. */
    UPROPERTY(Transient)
    TArray<UStaticMeshComponent*> SpawnedPillars;
};