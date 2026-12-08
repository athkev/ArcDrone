#include "DroneTrainingManager.h"
#include "DroneLearningPolicyInit.h"
#include "DroneObstacleSpawner.h"
#include "../Drone/DronePawn.h"
#include "DroneInteractor.h"
#include "LearningAgentsManager.h"
#include "LearningAgentsPolicy.h"
#include "LearningAgentsNeuralNetwork.h"
#include "LearningNeuralNetwork.h"
#include "../Drone/DroneMovementComponent.h"
#include "../Drone/DroneThrusterAssembly.h"
#include "../Drone/ThrusterComponent.h"
#include "../Drone/DroneSensorComponent.h"
#include "../Drone/DroneConfig.h"
#include "../Drone/DroneHeadingObjective.h"
#include "Kismet/GameplayStatics.h"
#include "DrawDebugHelpers.h"
#include "LearningAgentsCritic.h"
#include "LearningAgentsPPOTrainer.h"
#include "LearningAgentsCommunicator.h"
#include "LearningAgentsTrainingEnvironment.h"
#include "AIController.h"
#include "BrainComponent.h"
#include "TimerManager.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "NavigationSystem.h"   // Phase 5: NavMesh path queries
#include "NavigationPath.h"     // Phase 5: UNavigationPath
#include "Algo/Sort.h"
#if WITH_EDITOR
#include "FileHelpers.h"
#endif

ADroneTrainingManager* GDroneTrainingManager = nullptr;

namespace
{
    static FVector ResolveLookPastTarget(const FVector& DroneLoc, const FVector& TargetLoc, float LookPastDistance)
    {
        FVector ToTarget = FVector(TargetLoc.X - DroneLoc.X, TargetLoc.Y - DroneLoc.Y, 0.f);
        FVector Dir2D = ToTarget.GetSafeNormal();
        if (Dir2D.IsNearlyZero())
        {
            Dir2D = FVector::ForwardVector;
        }

        FVector LookAt = TargetLoc + (Dir2D * FMath::Max(LookPastDistance, 100.f));
        LookAt.Z = TargetLoc.Z;
        return LookAt;
    }

    static FVector ResolveDesiredLookDir2D(const ADronePawn* Drone, const FDroneTrainingState& State, float* OutYawErrorDeg = nullptr)
    {
        const FVector DesiredLookDir = DroneHeadingObjective::GetDesiredFacingDirectionXY(
            Drone, State.bUseEpisodeLookAt, State.EpisodeLookAtTarget, State.EpisodeTarget);

        if (OutYawErrorDeg && Drone)
        {
            *OutYawErrorDeg = DroneHeadingObjective::GetHorizontalFacingErrorDegrees(Drone, DesiredLookDir);
        }
        return DesiredLookDir;
    }

    static bool IsPhase2Training(const EDroneTrainingPhase Phase)
    {
        return Phase == EDroneTrainingPhase::Phase2_FixedYaw;
    }

    static float GetNoProgressTimeoutSec(const UDroneConfig* Config, const EDroneTrainingPhase Phase)
    {
        if (Config && IsPhase2Training(Phase) && Config->Phase2NoProgressTimeout > 0.f)
        {
            return Config->Phase2NoProgressTimeout;
        }
        return Config ? Config->NoProgressTimeout : 6.f;
    }

    static float GetProgressDistanceEpsilonCm(const UDroneConfig* Config, const EDroneTrainingPhase Phase)
    {
        if (Config && IsPhase2Training(Phase) && Config->Phase2ProgressDistanceEpsilonCm > 0.f)
        {
            return Config->Phase2ProgressDistanceEpsilonCm;
        }
        return Config ? Config->ProgressDistanceEpsilonCm : 35.f;
    }

    static float GetPathLookAheadDistanceCm(const UDroneConfig* Config, const float SpeedLimitCmSec)
    {
        if (!Config)
        {
            return 400.f;
        }
        const float SpeedForLookAhead = FMath::Max(SpeedLimitCmSec, 1.f);
        const float Horizon = FMath::Max(Config->PathLookAheadTimeHorizon, 0.01f);
        const float MinLA = FMath::Max(Config->PathLookAheadDistance, 1.f);
        const float MaxLA = FMath::Max(Config->PathLookAheadMaxDistance, MinLA);
        return FMath::Clamp(SpeedForLookAhead * Horizon, MinLA, MaxLA);
    }

    static float GetBrakingStartDistanceCm(const UDroneConfig* Config, const EDroneTrainingPhase Phase, const float VelActiveCeilingCmSec)
    {
        if (!Config)
        {
            return 1000.f;
        }

        if (IsPhase2Training(Phase) && Config->Phase2BrakingStartDistanceCm > 0.f)
        {
            return Config->Phase2BrakingStartDistanceCm;
        }

        float BrakingStart = Config->BrakingStartDistanceCm;
        if (Config->bScaleBrakingStartWithLookAhead)
        {
            const float LookAhead = GetPathLookAheadDistanceCm(Config, VelActiveCeilingCmSec);
            const float SuccessRadius = FMath::Max(Config->JackpotSuccessRadiusCm, 50.f);
            BrakingStart = FMath::Max(BrakingStart, LookAhead + SuccessRadius);
        }

        return BrakingStart;
    }

    static float GetSpeedUtilizationFadeRadiusCm(const UDroneConfig* Config, const EDroneTrainingPhase Phase)
    {
        if (Config && IsPhase2Training(Phase) && Config->Phase2SpeedUtilizationFadeRadius > 0.f)
        {
            return Config->Phase2SpeedUtilizationFadeRadius;
        }
        return Config ? Config->SpeedUtilizationFadeRadius : 600.f;
    }

    static float GetStayAloftMaxAltitudeDiffCm(const UDroneConfig* Config, const EDroneTrainingPhase Phase)
    {
        if (Config && IsPhase2Training(Phase) && Config->Phase2StayAloftMaxAltitudeDiffCm > 0.f)
        {
            return Config->Phase2StayAloftMaxAltitudeDiffCm;
        }
        return Config ? Config->StayAloftMaxAltitudeDiffCm : 250.f;
    }

    static float GetPhase2MaxSampledSpeedLimitCm(const UDroneConfig* Config)
    {
        if (!Config || Config->Phase2MaxSampledSpeedLimitCm <= 0.f)
        {
            return Config ? Config->MaxAllowedSpeed : 2000.f;
        }
        return FMath::Max(Config->Phase2MaxSampledSpeedLimitCm, Config->MinTrainingSpeedLimit);
    }

    static FString BuildSortedThrusterSignature(const ADronePawn* Drone)
    {
        if (!Drone || !Drone->MovementComp)
        {
            return TEXT("none");
        }
        return Drone->MovementComp->GetThrusterOrderSignature();
    }
}

void UDroneTrainingEnvironment::GatherAgentReward_Implementation(float& OutReward, const int32 AgentId)
{
    if (GDroneTrainingManager) OutReward = GDroneTrainingManager->GetLastStepReward(AgentId);
}

void UDroneTrainingEnvironment::GatherAgentCompletion_Implementation(ELearningAgentsCompletion& OutCompletion, const int32 AgentId)
{
    if (GDroneTrainingManager) OutCompletion = GDroneTrainingManager->GetCurrentCompletion(AgentId);
}

void UDroneTrainingEnvironment::ResetAgentEpisode_Implementation(const int32 AgentId)
{
    // The environment requires us to implement this if the Trainer decides to reset the episode internally.
    if (GDroneTrainingManager) GDroneTrainingManager->ResetAgent(AgentId, "ENVIRONMENT REQUESTED RESET");
}

ADroneTrainingManager::ADroneTrainingManager()
{
	PrimaryActorTick.bCanEverTick = true;
	AgentsManager = CreateDefaultSubobject<ULearningAgentsManager>(TEXT("AgentsManager"));
	Interactor = CreateDefaultSubobject<UDroneInteractor>(TEXT("Interactor"));
	Policy = CreateDefaultSubobject<ULearningAgentsPolicy>(TEXT("Policy"));

	TrainingEnvironment = CreateDefaultSubobject<UDroneTrainingEnvironment>(TEXT("TrainingEnvironment"));
	Critic = CreateDefaultSubobject<ULearningAgentsCritic>(TEXT("Critic"));
	PPOTrainer = CreateDefaultSubobject<ULearningAgentsPPOTrainer>(TEXT("PPOTrainer"));
}

void ADroneTrainingManager::BeginPlay()
{
    Super::BeginPlay();

    // CRITICAL FIX: Must explicitly assign the global pointer during BeginPlay so PIE 
    // duplication properly binds the callbacks instead of leaving them nulled out!
    GDroneTrainingManager = this;

    // CDO Blueprint Corruption Fix: Dynamically recreate any missing subobjects
    if (!AgentsManager) { AgentsManager = NewObject<ULearningAgentsManager>(this, TEXT("AgentsManager_Dyn")); AgentsManager->RegisterComponent(); }
    if (!Interactor) { Interactor = NewObject<UDroneInteractor>(this, TEXT("Interactor_Dyn")); }
    if (!Policy) { Policy = NewObject<ULearningAgentsPolicy>(this, TEXT("Policy_Dyn")); }
    if (!TrainingEnvironment) { TrainingEnvironment = NewObject<UDroneTrainingEnvironment>(this, TEXT("TrainingEnvironment_Dyn")); }
    if (!Critic) { Critic = NewObject<ULearningAgentsCritic>(this, TEXT("Critic_Dyn")); }
    if (!PPOTrainer) { PPOTrainer = NewObject<ULearningAgentsPPOTrainer>(this, TEXT("PPOTrainer_Dyn")); }

    // SESSION STARTUP VALIDATION: Log the exact config so misconfigured phases/assets
    // are caught immediately rather than silently corrupting 30 minutes of training.
    UE_LOG(LogTemp, Warning, TEXT("========== DRONE TRAINING SESSION START =========="));
    UE_LOG(LogTemp, Warning, TEXT("  Phase     : curriculum %d / enum %d (%s)"),
        (int32)CurrentTrainingPhase + 1,
        (int32)CurrentTrainingPhase,
        CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly    ? TEXT("Position Only")    :
        CurrentTrainingPhase == EDroneTrainingPhase::Phase2_FixedYaw        ? TEXT("Fixed Yaw")        :
        CurrentTrainingPhase == EDroneTrainingPhase::Phase3_FullDecoupling       ? TEXT("Full Decoupling")       :
        CurrentTrainingPhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking ? TEXT("Moving Look-At")      :
        CurrentTrainingPhase == EDroneTrainingPhase::Phase5_ContinuousPatrol     ? TEXT("Continuous Patrol")   :
        CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor      ? TEXT("NavMesh Corridor")    :
                                                                              TEXT("Unknown"));
    UE_LOG(LogTemp, Warning, TEXT("  Mode      : %s"), bIsTraining ? TEXT("TRAINING (PPO + Python)") : TEXT("INFERENCE (policy frozen)"));
    UE_LOG(LogTemp, Warning, TEXT("  PolicyNet : %s"), NeuralNetAsset ? TEXT("Loaded from asset") : TEXT("*** MISSING — will randomize! ***"));
    UE_LOG(LogTemp, Warning, TEXT("  CriticNet : %s"), CriticNeuralNetAsset ? TEXT("Loaded from asset") : TEXT("No asset — will randomize"));
    UE_LOG(LogTemp, Warning, TEXT("=================================================="));

    if (Interactor)
    {
        Interactor->ResetDiagnostics();
    }

    ActiveCheckpointDirectory = ResolveCheckpointDirectory();
    const FDroneCheckpointMetadata ExpectedMeta = DroneLearningPolicyInit::BuildExpectedMetadata(
        DroneConfig, nullptr, GetPhaseDisplayName(CurrentTrainingPhase));

    if (AgentsManager)
    {
        AgentsManager->SetMaxAgentNum(NumAgentsX * NumAgentsY);
        ULearningAgentsManager* ManagerRef = AgentsManager;

        ULearningAgentsInteractor* InteractorRef = Interactor;
        if (Interactor)
        {
            Interactor->SetupInteractor(ManagerRef);
        }

        if (Policy && Interactor)
        {
            FString PreloadStatus;
            const bool bSnapshotLoaded = DroneLearningPolicyInit::TryPreloadCompatiblePolicyAsset(
                NeuralNetAsset,
                ActiveCheckpointDirectory,
                ExpectedMeta,
                bAllowIncompatibleCheckpointLoad,
                PreloadStatus);

            const bool bShouldReinit = !bSnapshotLoaded &&
                (NeuralNetAsset == nullptr ||
                 NeuralNetAsset->NeuralNetworkData == nullptr ||
                 NeuralNetAsset->NeuralNetworkData->IsEmpty());

            Policy->SetupPolicy(ManagerRef, InteractorRef, nullptr, NeuralNetAsset, nullptr, true, bShouldReinit, true);

            DroneLearningPolicyInit::ApplyDiskSnapshotsToLivePolicy(
                Policy,
                ActiveCheckpointDirectory,
                ExpectedMeta,
                bAllowIncompatibleCheckpointLoad);

            CheckpointStatusMessage = PreloadStatus;
            if (ULearningAgentsNeuralNetwork* LivePolicyNet = Policy->GetPolicyNetworkAsset())
            {
                TransientPolicyNet = LivePolicyNet;
            }
        }

        ULearningAgentsPolicy* PolicyRef = Policy;
        ULearningAgentsTrainingEnvironment* EnvRef = TrainingEnvironment;
        ULearningAgentsCritic* CriticRef = Critic;

        if (bIsTraining && !bRunDeterministicActuatorCalibration)
        {
            if (TrainingEnvironment)
            {
                TrainingEnvironment->SetupTrainingEnvironment(ManagerRef);
            }
            if (Critic && Policy && Interactor)
            {
                FString CriticStatus;
                const bool bCriticSnapshotLoaded = DroneLearningPolicyInit::TryPreloadCompatibleCriticAsset(
                    CriticNeuralNetAsset,
                    ActiveCheckpointDirectory,
                    ExpectedMeta,
                    bAllowIncompatibleCheckpointLoad,
                    CriticStatus);

                const bool bShouldReinitCritic = !bCriticSnapshotLoaded &&
                    (CriticNeuralNetAsset == nullptr ||
                     CriticNeuralNetAsset->NeuralNetworkData == nullptr ||
                     CriticNeuralNetAsset->NeuralNetworkData->IsEmpty());

                Critic->SetupCritic(ManagerRef, InteractorRef, PolicyRef, CriticNeuralNetAsset, bShouldReinitCritic, FLearningAgentsCriticSettings(), 1234);

                DroneLearningPolicyInit::ApplyDiskSnapshotToLiveCritic(
                    Critic,
                    ActiveCheckpointDirectory,
                    ExpectedMeta,
                    bAllowIncompatibleCheckpointLoad);

                if (ULearningAgentsNeuralNetwork* LiveCriticNet = Critic->GetCriticNetworkAsset())
                {
                    TransientCriticNet = LiveCriticNet;
                }
            }

            if (PPOTrainer && TrainingEnvironment && Critic && Policy && Interactor)
            {
                FString UniqueRunName = FString::Printf(TEXT("TensorBoard/runs/%s"), *FDateTime::Now().ToString(TEXT("%Y%m%d_%H%M%S")));

                FLearningAgentsTrainerProcessSettings ProcessSettings;
                ProcessSettings.TaskName = UniqueRunName;

                FLearningAgentsCommunicator Comm = ULearningAgentsCommunicatorLibrary::MakeSharedMemoryTrainingProcess(ProcessSettings);
                FLearningAgentsPPOTrainerSettings TrainerSettings;
                TrainerSettings.MaximumRecordedStepsPerIteration = 30000;

                PPOTrainer->SetupPPOTrainer(ManagerRef, InteractorRef, EnvRef, PolicyRef, CriticRef, Comm, TrainerSettings);
                GetWorldTimerManager().SetTimer(SaveTimerHandle, this, &ADroneTrainingManager::SavePolicyToAsset, 60.0f, true);
            }
        }

        if (DroneClass)
        {
            const float StartX = -(NumAgentsX * AgentSpacing) / 2.f;
            const float StartY = -(NumAgentsY * AgentSpacing) / 2.f;

            for (int32 x = 0; x < NumAgentsX; ++x)
            {
                for (int32 y = 0; y < NumAgentsY; ++y)
                {
                    FVector CellLocation(StartX + (x * AgentSpacing), StartY + (y * AgentSpacing), SpawnHeight);

                    if (CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor)
                    {
                        CellLocation = FindValidSpawnLocation(CellLocation);
                    }

                    const bool bCalmBaselineSpawn = (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly)
                        && (!DroneConfig || DroneConfig->bEnforceCalmPhase1Baseline);
                    const float MaxCalmTilt = DroneConfig ? DroneConfig->BaselinePhase1MaxSpawnTiltDeg : 5.f;
                    const float RandomPitch = bCalmBaselineSpawn ? FMath::RandRange(-MaxCalmTilt, MaxCalmTilt) : (FMath::RandBool() ? 1.f : -1.f) * FMath::RandRange(15.f, 45.f);
                    const float RandomRoll  = bCalmBaselineSpawn ? FMath::RandRange(-MaxCalmTilt, MaxCalmTilt) : (FMath::RandBool() ? 1.f : -1.f) * FMath::RandRange(15.f, 45.f);
                    const float RandomYaw   = FMath::RandRange(0.f, 360.f);
                    const FRotator SpawnRotation(RandomPitch, RandomYaw, RandomRoll);

                    ADronePawn* NewDrone = GetWorld()->SpawnActor<ADronePawn>(DroneClass, CellLocation, SpawnRotation);
                    if (NewDrone)
                    {
                        if (DroneConfig)
                        {
                            NewDrone->ApplyPhysicsProfileCalibration(DroneConfig->PhysicsProfile);
                        }
                        if (NewDrone->MovementComp)
                        {
                            NewDrone->MovementComp->ValidateAndBuildSlotTable();
                        }

                        const int32 NewAgentId = AgentsManager->AddAgent(NewDrone);

                        FDroneTrainingState NewState;
                        NewState.Drone = NewDrone;
                        NewState.AgentId = NewAgentId;
                        NewState.SpawnLocation = CellLocation;
                        ActiveDrones.Add(NewState);

                        ResetAgent(NewAgentId, "INITIAL SPAWN");
                    }
                }
            }
        }
    }

    const ADronePawn* SampleDrone = (ActiveDrones.Num() > 0) ? ActiveDrones[0].Drone : nullptr;
    LogEffectiveStartupConfiguration(SampleDrone);
}

void ADroneTrainingManager::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    // CRITICAL: Null out the global so GatherAgentReward callbacks can't dereference
    // this actor after it has been destroyed during PIE stop, preventing stale-reward
    // injection into the newly initialized gradient pool on the next PIE session.
    if (GDroneTrainingManager == this)
    {
        // Emergency save: fires ONLY if the user killed PIE without pressing GracefullyStopTraining.
        // (GracefullyStopTraining sets bIsTraining=false, so this branch is a no-op in normal flow.)
        if (bIsTraining)
        {
            bIsTraining = false;
            GetWorldTimerManager().ClearTimer(SaveTimerHandle);
            SavePolicyToAsset();
        }
        GDroneTrainingManager = nullptr;
    }

    TransientPolicyNet = nullptr;
    TransientCriticNet = nullptr;

    GetWorldTimerManager().ClearTimer(SaveTimerHandle);
    Super::EndPlay(EndPlayReason);
}

void ADroneTrainingManager::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);
    if (ActiveDrones.IsEmpty()) return;

    if (bRunDeterministicActuatorCalibration)
    {
        StepDeterministicActuatorCalibration(DeltaTime);
        return;
    }

    const bool bPhase1CalmGuard = (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly)
        && DroneConfig && DroneConfig->bEnforceCalmPhase1Baseline;
    const float EffectiveWindStrength = bPhase1CalmGuard ? 0.f : (DroneConfig ? DroneConfig->WindStrength : 0.f);
    const float EffectiveFailureChance = bPhase1CalmGuard ? 0.f : (DroneConfig ? DroneConfig->ThrusterFailureChancePerSecond : 0.f);
    const float EffectiveImpactChance = bPhase1CalmGuard ? 0.f : (DroneConfig ? DroneConfig->ImpactPunchChancePerSecond : 0.f);

    if (DroneConfig && EffectiveWindStrength > 0.f)
    {
        WindTimer += DeltaTime;
        if (WindTimer >= DroneConfig->WindGustInterval)
        {
            WindTimer = 0.f;
            CurrentWindDirection = FMath::VRand();
            CurrentWindDirection.Z = FMath::RandRange(-0.2f, 0.2f);
            CurrentWindDirection = CurrentWindDirection.GetSafeNormal();
        }
    }

    for (int32 i = 0; i < ActiveDrones.Num(); ++i)
    {
        FDroneTrainingState& State = ActiveDrones[i];
        if (!State.Drone || State.AgentId == -1) continue;
        State.bTerminatedThisTick = false;

        State.TimeInEpisode += DeltaTime;
        State.TimeSinceReset += DeltaTime;
        State.TimeSinceLastWaypoint += DeltaTime;

        if (CurrentTrainingPhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking)
        {
            State.TimeSinceLastPositionJackpot += DeltaTime;
            UpdatePhase4LookAt(State, DeltaTime);
        }

        if (CurrentTrainingPhase == EDroneTrainingPhase::Phase5_ContinuousPatrol && State.TimeSinceLastWaypoint > 25.0f && !State.bTerminatedThisTick)
        {
            State.bTerminatedThisTick = true;
            State.LastResetReason = "WAYPOINT TIMEOUT (Farming Prevented)";
            State.PendingReward += (DroneConfig ? DroneConfig->RewardWeights.BoundsPenalty : -5.0f);
            if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
            else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
        }

        // --- PHASE 5: NavMesh corridor waypoint advancement (mirrors BTTask_FollowNavPath) ---
        if (CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor
            && !State.bTerminatedThisTick && State.Drone)
        {
            const FVector DroneLoc5 = State.Drone->GetActorLocation();

            if (State.NavWaypoints.Num() > 0 &&
                State.CurrentNavWaypointIndex < State.NavWaypoints.Num())
            {
                const FVector CurrentWpRaw = State.NavWaypoints[State.CurrentNavWaypointIndex];

                // --- PURE PURSUIT ALGORITHM (Path-Projected Carrot) ---
                // Instead of moving a target freely over time, we strictly project the drone's
                // current true location onto the NavMesh string, then look ahead D units.
                // If the drone slows down, the target slows down. It never pulls through inner walls.
                //
                // Dynamic look-ahead: carrot = SpeedLimit x TimeHorizon, so at high speed limits
                // the carrot stays proportionally ahead and fully utilises the available velocity budget.
                const float ActiveSpeed   = (State.EpisodeSpeedLimit > 1.f)
                    ? State.EpisodeSpeedLimit
                    : (DroneConfig ? DroneConfig->MaxAllowedSpeed : 1000.f);
                const float TimeHorizon   = DroneConfig ? DroneConfig->PathLookAheadTimeHorizon  : 0.6f;
                const float MinLookAhead  = DroneConfig ? DroneConfig->PathLookAheadDistance     : 400.f;
                const float MaxLookAhead  = DroneConfig ? DroneConfig->PathLookAheadMaxDistance  : 1500.f;
                const float PathLookAhead = FMath::Clamp(ActiveSpeed * TimeHorizon, MinLookAhead, MaxLookAhead);
                float CrossTrackErrorSq = 0.f;
                float CornerScalar = DroneConfig ? DroneConfig->CornerLookAheadScalar : 1.0f;
                State.EpisodeTarget = CalculatePurePursuitTarget(State.NavWaypoints, DroneLoc5, PathLookAhead, CornerScalar, &CrossTrackErrorSq);

                if (DroneConfig && FMath::Sqrt(CrossTrackErrorSq) > DroneConfig->MaxCrossTrackError)
                {
                    // Force recalibration
                    TArray<FVector> NewPath = FindValidNavWaypoints(DroneLoc5);
                    if (NewPath.Num() >= 2)
                    {
                        State.NavWaypoints = NewPath;
                        State.CurrentNavWaypointIndex = 1;
                        State.EpisodeTarget = CalculatePurePursuitTarget(NewPath, DroneLoc5, PathLookAhead, CornerScalar);
                    }
                    else
                    {
                        State.bTerminatedThisTick = true;
                        State.LastResetReason     = "PHASE5 DEVIATION RECALIBRATION FAILED";
                        if (bIsTraining) State.CurrentCompletion = ELearningAgentsCompletion::Termination;
                        else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                        continue; // Skip the rest of the tick for this agent
                    }
                }

                State.Drone->SetCommanderTargetLocation(State.EpisodeTarget);

#if WITH_EDITOR
                if (bDrawNavWaypoints && (i == 0 || bDrawAllDebugTargets))
                {
                    for (int32 wpIdx = FMath::Max(0, State.CurrentNavWaypointIndex - 1); wpIdx < State.NavWaypoints.Num(); ++wpIdx)
                    {
                        DrawDebugSphere(GetWorld(), State.NavWaypoints[wpIdx], 20.f, 8, FColor::Purple, false, -1.f);
                        if (wpIdx > 0) // Connecting lines
                        {
                            DrawDebugLine(GetWorld(), State.NavWaypoints[wpIdx - 1], State.NavWaypoints[wpIdx], FColor::Purple, false, -1.f, 0, 4.0f);
                        }
                    }
                }
#endif


                // --- Waypoint reached? (measured to the RAW corner, not the lagging interp) ---
                const float AcceptR = DroneConfig ? DroneConfig->NavWaypointAcceptanceRadius : 250.f;
                if (FVector::Dist(DroneLoc5, CurrentWpRaw) <= AcceptR)
                {
                    // Waypoint bonus
                    State.PendingReward    += (DroneConfig ? DroneConfig->NavWaypointBonus : 30.f);
                    State.TimeSinceNavWaypoint = 0.f;
                    State.CurrentNavWaypointIndex++;

                    if (State.CurrentNavWaypointIndex < State.NavWaypoints.Num())
                    {
                        // Wait for drone to round the corner completely before updating LookAhead target.
                        const int32 LookAheadIdx    = FMath::Min(
                            State.CurrentNavWaypointIndex + 1, State.NavWaypoints.Num() - 1);
                        const float LookPastDistance = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
                        State.EpisodeLookAtTarget   = ResolveLookPastTarget(CurrentWpRaw, State.NavWaypoints[LookAheadIdx], LookPastDistance);
                        State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
                        State.PreviousDistanceToTarget = FVector::Dist(DroneLoc5,
                            State.NavWaypoints[State.CurrentNavWaypointIndex]);
                    }
                    else
                    {
                        // All waypoints completed — jackpot then generate a new path
                        State.PendingReward += DroneConfig
                            ? DroneConfig->RewardWeights.SuccessJackpotReward
                            : 150.f;

                        TArray<FVector> NewPath = FindValidNavWaypoints(DroneLoc5);
                        if (NewPath.Num() >= 2)
                        {
                            State.NavWaypoints              = NewPath;
                            State.CurrentNavWaypointIndex   = 1;
                            // Speed-scaled look-ahead for the freshly generated path leg.
                            const float NewActiveSpeed  = (State.EpisodeSpeedLimit > 1.f)
                                ? State.EpisodeSpeedLimit
                                : (DroneConfig ? DroneConfig->MaxAllowedSpeed : 1000.f);
                            const float NewPathLookAhead = FMath::Clamp(
                                NewActiveSpeed * (DroneConfig ? DroneConfig->PathLookAheadTimeHorizon : 0.6f),
                                DroneConfig ? DroneConfig->PathLookAheadDistance    : 400.f,
                                DroneConfig ? DroneConfig->PathLookAheadMaxDistance : 1500.f);
                            State.EpisodeTarget             = CalculatePurePursuitTarget(NewPath, DroneLoc5, NewPathLookAhead, DroneConfig ? DroneConfig->CornerLookAheadScalar : 1.0f);
                            const int32 LookAheadIdx        = FMath::Min(2, NewPath.Num() - 1);
                            const float LookPastDistance = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
                            State.EpisodeLookAtTarget       = ResolveLookPastTarget(NewPath[1], NewPath[LookAheadIdx], LookPastDistance);
                            State.Drone->SetCommanderTargetLocation(DroneLoc5);
                            State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
                            State.PreviousDistanceToTarget  = FVector::Dist(DroneLoc5, NewPath[1]);
                            State.TimeSinceNavWaypoint      = 0.f;
                        }
                        else
                        {
                            // Cannot find a new path — terminate cleanly
                            State.bTerminatedThisTick = true;
                            State.LastResetReason     = "PHASE5 PATH COMPLETE";
                            if (bIsTraining) State.CurrentCompletion = ELearningAgentsCompletion::Termination;
                            else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                        }
                    }
                }
                else
                {
                    // Accumulate per-waypoint timeout
                    State.TimeSinceNavWaypoint += DeltaTime;
                    const float WpTimeout = DroneConfig ? DroneConfig->NavWaypointTimeout : 20.f;
                    if (State.TimeSinceNavWaypoint > WpTimeout && !State.bTerminatedThisTick)
                    {
                        State.bTerminatedThisTick = true;
                        State.LastResetReason     = "WAYPOINT TIMEOUT";
                        State.PendingReward += (DroneConfig ? DroneConfig->RewardWeights.BoundsPenalty : -5.f);
                        if (bIsTraining) State.CurrentCompletion = ELearningAgentsCompletion::Termination;
                        else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                    }
                }
            }
        } // end Phase 5 waypoint update

        if (State.bRecentlyReset && State.TimeSinceReset > 1.0f)
        {
            State.bRecentlyReset = false;
        }

        // --- OBSTACLE RESPAWN SYNC GATE ---
        // If a respawn is queued and this agent hasn't already terminated, force-truncate it
        // now so it drains through ResetAgent immediately rather than grinding out its episode.
        // Truncation (not Termination) is used so PPO treats it as a natural episode boundary —
        // the bootstrap value is preserved and the reward signal stays clean.
        if (bPendingObstacleRespawn && !State.bTerminatedThisTick)
        {
            State.bTerminatedThisTick = true;
            State.LastResetReason = "OBSTACLE RESPAWN SYNC";
            if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Truncation; }
            else             { ResetAgent(State.AgentId, State.LastResetReason); continue; }
        }

        // Push global debug toggles downstream to the drone
        bool bShouldDrawLines = (i == 0 || bDrawAllDebugTargets);
        if (State.Drone)
        {
            if (UDroneMovementComponent* MoveComp = State.Drone->FindComponentByClass<UDroneMovementComponent>())
            {
                MoveComp->SetDrawDebugForces(bDrawThrusterForces && bShouldDrawLines);
            }
            if (UDroneSensorComponent* SensorComp = State.Drone->FindComponentByClass<UDroneSensorComponent>())
            {
                SensorComp->bDrawDebugLines = bDrawSensorLines && bShouldDrawLines;
                // SYNC: Keep sensor ray length in-step with the config value.
                // The SensorComponent has its own Range property that defaults to 1000;
                // without this sync the debug lines and the actual hit-distance would
                // disagree with whatever is set in DroneConfig::SensorRange.
                if (DroneConfig && DroneConfig->SensorRange >= 0.f)
                {
                    SensorComp->Range = DroneConfig->SensorRange;
                }
                if (DroneConfig)
                {
                    SensorComp->DroneRadius = DroneConfig->GetEffectiveEnvelopeRadiusCm();
                    SensorComp->EnvelopeExtentsCm = DroneConfig->PhysicsProfile.CollisionEnvelopeExtentsCm;
                    SensorComp->bUseDirectionalEnvelope = DroneConfig->PhysicsProfile.bUseDirectionalSensorEnvelope;
                }
            }
        }

        // --- THRUSTER FAILURE LOGIC (slot-ordered) ---
        if (DroneConfig && EffectiveFailureChance > 0.0f && !State.bRecentlyReset && !State.bTerminatedThisTick)
        {
            if (FMath::FRand() < (EffectiveFailureChance * DeltaTime))
            {
                if (State.Drone && State.Drone->MovementComp)
                {
                    bool bHasFailedThruster = false;
                    TArray<int32> HealthySlots;
                    for (int32 SlotIdx = 0; SlotIdx < DroneSchemaConstants::NumThrusterSlots; ++SlotIdx)
                    {
                        UThrusterComponent* Thr = State.Drone->MovementComp->GetThrusterBySlotIndex(SlotIdx);
                        if (Thr && Thr->IsDetached())
                        {
                            bHasFailedThruster = true;
                            break;
                        }
                        else if (Thr && Thr->IsOperational())
                        {
                            HealthySlots.Add(SlotIdx);
                        }
                    }

                    if (!bHasFailedThruster && HealthySlots.Num() > 0)
                    {
                        const int32 ChosenSlotIdx = HealthySlots[FMath::RandRange(0, HealthySlots.Num() - 1)];
                        UThrusterComponent* HitThruster = State.Drone->MovementComp->GetThrusterBySlotIndex(ChosenSlotIdx);
                        if (HitThruster)
                        {
                            const FVector ImpulseDir = FMath::VRand();
                            const FVector HitLocation = HitThruster->GetComponentLocation();
                            const float RawDamage = HitThruster->MaxHealth * 2.0f;
                            HitThruster->ApplyNormalizedDamage(1.0f, ImpulseDir, RawDamage, HitLocation);

                            State.bDisturbanceActive = true;
                            State.bRecoveredFromDisturbance = false;
                            State.ActiveDisturbanceType = TEXT("ThrusterDetach");
                            State.DisturbanceTimestampSec = State.TimeInEpisode;
                            State.DisturbanceSlotIndex = ChosenSlotIdx;
                            State.TimeInStableRecoveryEnvelopeSec = 0.f;
                            State.RecoveryDurationSec = -1.f;
                            State.Drone->MovementComp->ComputeHoverTrimThrottle(&State.bHoverFeasibleAfterFailure);
                        }

                        UE_LOG(LogTemp, Warning, TEXT("[Drone AI] Agent %d suffered thruster detachment on slot %s (HoverFeasible=%s)"),
                            State.AgentId,
                            *FDroneControlContract::SlotToShortName(FDroneControlContract::IndexToSlot(ChosenSlotIdx)).ToString(),
                            State.bHoverFeasibleAfterFailure ? TEXT("YES") : TEXT("NO"));
                    }
                }
            }
        }

        // --- IMPACT PUNCH LOGIC ---
        if (DroneConfig && EffectiveImpactChance > 0.0f && !State.bRecentlyReset && !State.bTerminatedThisTick && State.Drone)
        {
            if (FMath::FRand() < (EffectiveImpactChance * DeltaTime))
            {
                const bool bHitBody = (FMath::FRand() < DroneConfig->ImpactPunchBodyHitChance);
                FVector ImpulseDir = FMath::VRand();
                ImpulseDir *= FMath::Max(DroneConfig->ImpactPunchImpulseStrengthMultiplier, 0.0f);

                UPrimitiveComponent* PhysBody = State.Drone->GetPhysicsBody();

                if (bHitBody)
                {
                    if (PhysBody)
                    {
                        const FVector Extent = DroneConfig->PhysicsProfile.CollisionEnvelopeExtentsCm;
                        const FVector LocalOffset(
                            FMath::FRandRange(-Extent.X, Extent.X),
                            FMath::FRandRange(-Extent.Y, Extent.Y),
                            FMath::FRandRange(-Extent.Z, Extent.Z));
                        const FVector ImpactWorldPt = PhysBody->GetComponentTransform().TransformPositionNoScale(LocalOffset);

                        const float BodyDamage =
                            FMath::RandRange(DroneConfig->ImpactPunchBodyDamageMin, DroneConfig->ImpactPunchBodyDamageMax);

                        if (BodyDamage > 0.f)
                        {
                            PhysBody->AddImpulseAtLocation(ImpulseDir * State.Drone->BodyDamageImpulseStrength, ImpactWorldPt);
                            State.Drone->ModifyBodyHealth(-BodyDamage);

                            State.bDisturbanceActive = true;
                            State.bRecoveredFromDisturbance = false;
                            State.ActiveDisturbanceType = TEXT("Impulse");
                            State.DisturbanceTimestampSec = State.TimeInEpisode;
                            State.DisturbanceSlotIndex = INDEX_NONE;
                            State.TimeInStableRecoveryEnvelopeSec = 0.f;
                            State.RecoveryDurationSec = -1.f;
                        }
                    }
                }
                else if (State.Drone->MovementComp)
                {
                    TArray<int32> CandidateSlots;
                    for (int32 SlotIdx = 0; SlotIdx < DroneSchemaConstants::NumThrusterSlots; ++SlotIdx)
                    {
                        UThrusterComponent* Thr = State.Drone->MovementComp->GetThrusterBySlotIndex(SlotIdx);
                        if (Thr && !Thr->IsDetached())
                        {
                            CandidateSlots.Add(SlotIdx);
                        }
                    }

                    if (CandidateSlots.Num() > 0)
                    {
                        const int32 ChosenSlotIdx = CandidateSlots[FMath::RandRange(0, CandidateSlots.Num() - 1)];
                        UThrusterComponent* HitThruster = State.Drone->MovementComp->GetThrusterBySlotIndex(ChosenSlotIdx);
                        if (HitThruster)
                        {
                            const FVector HitLocation = HitThruster->GetComponentLocation();
                            const float NormalizedDamage = FMath::RandRange(
                                DroneConfig->ImpactPunchThrusterDamageNormalizedMin,
                                DroneConfig->ImpactPunchThrusterDamageNormalizedMax);

                            const float RawDamage = FMath::Clamp(NormalizedDamage, 0.f, 10.f) * HitThruster->MaxHealth;
                            HitThruster->ApplyNormalizedDamage(
                                NormalizedDamage,
                                ImpulseDir,
                                RawDamage,
                                HitLocation);

                            State.bDisturbanceActive = true;
                            State.bRecoveredFromDisturbance = false;
                            State.ActiveDisturbanceType = HitThruster->IsDetached() ? TEXT("ThrusterDetach") : TEXT("HealthDegradation");
                            State.DisturbanceTimestampSec = State.TimeInEpisode;
                            State.DisturbanceSlotIndex = ChosenSlotIdx;
                            State.TimeInStableRecoveryEnvelopeSec = 0.f;
                            State.RecoveryDurationSec = -1.f;
                            State.Drone->MovementComp->ComputeHoverTrimThrottle(&State.bHoverFeasibleAfterFailure);
                        }
                    }
                    else if (PhysBody)
                    {
                        const float BodyDamage = FMath::RandRange(DroneConfig->ImpactPunchBodyDamageMin, DroneConfig->ImpactPunchBodyDamageMax);
                        if (BodyDamage > 0.f)
                        {
                            PhysBody->AddImpulseAtLocation(ImpulseDir * State.Drone->BodyDamageImpulseStrength, PhysBody->GetComponentLocation());
                            State.Drone->ModifyBodyHealth(-BodyDamage);
                        }
                    }
                }
            }
        }

        if (DroneConfig && EffectiveWindStrength > 0.f && State.Drone)
        {
            if (UPrimitiveComponent* PhysBody = State.Drone->GetPhysicsBody())
            {
                PhysBody->AddForce(CurrentWindDirection * EffectiveWindStrength * PhysBody->GetMass());
            }
        }

        UpdateDisturbanceRecoveryMetrics(State, DeltaTime);

        // --- 2. Global Timeout Check ---
        if (DroneConfig && State.TimeInEpisode >= DroneConfig->MaxEpisodeTime)
        {
            State.bTerminatedThisTick = true;
            State.LastResetReason = "TIMEOUT";
            if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Truncation; }
            else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
        }

        float distFromTarget = FVector::Dist(State.Drone->GetActorLocation(), State.EpisodeTarget);
        if (!State.bTerminatedThisTick && DroneConfig && distFromTarget > DroneConfig->LostDistance)
        {
            State.bTerminatedThisTick = true;
            State.LastResetReason = "LOST (Too Far)";
            State.PendingReward += (DroneConfig->RewardWeights.BoundsPenalty * 2.0f);
            if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
            else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
        }

        // Sustained yaw-spin guard: truncate spin-farming loops that can score high while going nowhere.
        // Near the episode target, accumulation is suspended so heading corrections are not truncated (Tier 3).
        if (!State.bTerminatedThisTick && DroneConfig)
        {
            if (UPrimitiveComponent* PhysBody = State.Drone->GetPhysicsBody())
            {
                const float YawRateDegPerSec = FMath::Abs(PhysBody->GetPhysicsAngularVelocityInDegrees().Z);
                State.LastYawRateDegPerSec = YawRateDegPerSec;

                const float DistXYSpinGate = FVector::Dist2D(State.Drone->GetActorLocation(), State.EpisodeTarget);
                const float SuspendRadius = DroneConfig->SpinTerminationSuspendNearTargetRadiusCm;
                const bool bSuspendSpinTermination =
                    SuspendRadius > KINDA_SMALL_NUMBER && DistXYSpinGate <= SuspendRadius;

                if (bSuspendSpinTermination)
                {
                    State.TimeHighYawSpin = 0.f;
                }
                else if (DroneConfig->SpinTerminationYawRateDegPerSec > KINDA_SMALL_NUMBER
                         && YawRateDegPerSec > DroneConfig->SpinTerminationYawRateDegPerSec)
                {
                    State.TimeHighYawSpin += DeltaTime;
                    if (DroneConfig->SpinTerminationDuration > 0.f
                        && State.TimeHighYawSpin >= DroneConfig->SpinTerminationDuration)
                    {
                        State.bTerminatedThisTick = true;
                        State.LastResetReason = "SPIN_LIMIT";
                        State.PendingReward += (DroneConfig->RewardWeights.CrashPenalty * 0.5f);
                        if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Truncation; }
                        else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                    }
                }
                else
                {
                    State.TimeHighYawSpin = 0.f;
                }
            }
        }

        // No-progress timeout: ensures target-reaching remains dominant over hover/survival farming.
        if (!State.bTerminatedThisTick && DroneConfig && !State.bRecentlyReset)
        {
            if (State.BestDistanceToTarget >= BIG_NUMBER)
            {
                State.BestDistanceToTarget = distFromTarget;
            }

            const float AbsZErrTick = FMath::Abs(State.EpisodeTarget.Z - State.Drone->GetActorLocation().Z);
            const float SignedZErrTick = State.EpisodeTarget.Z - State.Drone->GetActorLocation().Z;
            if (State.BestAbsZErrorCm < 0.f)
            {
                State.BestAbsZErrorCm = AbsZErrTick;
            }

            const float ProgressEpsilonCm = GetProgressDistanceEpsilonCm(DroneConfig, CurrentTrainingPhase);
            const bool bMade3DProgress = distFromTarget < (State.BestDistanceToTarget - ProgressEpsilonCm);
            const float XYDistTick = FVector::Dist2D(State.Drone->GetActorLocation(), State.EpisodeTarget);
            const bool bMadeZProgress = (SignedZErrTick > DroneConfig->ZProgressMinAltitudeErrorCm)
                && (XYDistTick < DroneConfig->ZProgressMaxXYCm)
                && (AbsZErrTick < (State.BestAbsZErrorCm - DroneConfig->ZProgressEpsilonCm));

            if (bMade3DProgress)
            {
                State.BestDistanceToTarget = distFromTarget;
                State.TimeWithoutProgress = 0.f;
            }
            if (bMadeZProgress)
            {
                State.BestAbsZErrorCm = AbsZErrTick;
                State.TimeWithoutProgress = 0.f;
            }
            if (!bMade3DProgress && !bMadeZProgress)
            {
                State.TimeWithoutProgress += DeltaTime;
                if (State.TimeWithoutProgress >= GetNoProgressTimeoutSec(DroneConfig, CurrentTrainingPhase))
                {
                    State.bTerminatedThisTick = true;
                    State.LastResetReason = "NO_PROGRESS";
                    State.PendingReward += (DroneConfig->RewardWeights.BoundsPenalty * 0.8f);
                    if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Truncation; }
                    else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                }
            }
        }

        // --- 3b. Stuck Detection (Phase 3+ only) ---
        // A slow-moving drone in Phase 1/2 is learning to hover — it is NOT physically stuck.
        // Stuck detection only makes sense in Phase 3+ where obstacle geometry can actually
        // wedge a drone and wasting the episode serves no learning purpose.
        static constexpr float StuckSpeedThreshold = 40.f;   // cm/s
        static constexpr float StuckTimeTolerance  = 6.0f;   // seconds
        static constexpr float StuckMinTargetDist  = 300.f;
        const bool bStuckCheckEnabled = (CurrentTrainingPhase == EDroneTrainingPhase::Phase3_FullDecoupling
                                      || CurrentTrainingPhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking
                                      || CurrentTrainingPhase == EDroneTrainingPhase::Phase5_ContinuousPatrol
                                      || CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor);
        if (bStuckCheckEnabled && !State.bTerminatedThisTick && !State.bRecentlyReset)
        {
            float currentSpeed = State.Drone->GetVelocity().Size();
            if (currentSpeed < StuckSpeedThreshold && distFromTarget > StuckMinTargetDist)
            {
                State.TimeAtLowSpeed += DeltaTime;
                if (State.TimeAtLowSpeed >= StuckTimeTolerance)
                {
                    State.bTerminatedThisTick = true;
                    State.LastResetReason = "STUCK";
                    State.PendingReward += (DroneConfig ? DroneConfig->RewardWeights.BoundsPenalty : -5.0f);
                    if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
                    else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                }
            }
            else
            {
                State.TimeAtLowSpeed = 0.f;
            }
        }
        else if (!bStuckCheckEnabled)
        {
            // Keep the timer zeroed in phases where the check is disabled so there
            // is no residual accumulation if the phase transitions mid-session.
            State.TimeAtLowSpeed = 0.f;
        }

        // --- 4. Crash / Impact Penalty Logic ---
        if (!State.bTerminatedThisTick && !State.bRecentlyReset) 
        {
            FRotator CurrentRot = State.Drone->GetActorRotation();
            float absRoll = FMath::Abs(FMath::UnwindDegrees(CurrentRot.Roll));
            float absPitch = FMath::Abs(FMath::UnwindDegrees(CurrentRot.Pitch));

            bool bIsFlipped = (absRoll > 80.f || absPitch > 80.f);

            if (bIsFlipped)
            {
                if (i == 0) DrawDebugSphere(GetWorld(), State.Drone->GetActorLocation(), 80.f, 8, FColor::Red, false, 0.1f);

                // FLIPPED TERMINATION TIMER: configurable safety timeout for sustained inversion.
                State.TimeFlipped += DeltaTime;
                const float FlipTerminationTimeout = DroneConfig ? DroneConfig->FlippedTerminationDuration : 0.3f;
                if (State.TimeFlipped >= FlipTerminationTimeout)
                {
                    State.bTerminatedThisTick = true;
                    State.LastResetReason = "FLIPPED";
                    State.PendingReward += DroneConfig ? DroneConfig->RewardWeights.CrashPenalty : -10.0f;
                    State.TimeFlipped = 0.f;
                    if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
                    else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                }
            }
            else
            {
                State.TimeFlipped = 0.f; // Upright — clear brief-tilt accumulation
            }

            if (State.bCrashed)
            {
                // Physical impact: apply flat penalty, do NOT terminate so the NN
                // can learn wall-bouncing and recovery dynamically.
                State.PendingReward += DroneConfig ? DroneConfig->RewardWeights.CrashPenalty : -10.0f;
                State.bCrashed = false;
                if (i == 0) DrawDebugSphere(GetWorld(), State.Drone->GetActorLocation(), 120.f, 12, FColor::Orange, false, 0.5f);
            }
        }

        // --- 5. Success Check (Hover + LookAt alignment required) ---
        // Thresholds / hold time from DroneConfig (Tier 4). Phase 1 skips yaw for success.
        if (!State.bTerminatedThisTick)
        {
            FVector activeTarget = State.EpisodeTarget;

            float distToTarget = FVector::Dist(State.Drone->GetActorLocation(), activeTarget);
            
            FRotator CurrentRot = State.Drone->GetActorRotation();
            bool bIsFlipped = (FMath::Abs(FMath::UnwindDegrees(CurrentRot.Roll)) > 70.f || FMath::Abs(FMath::UnwindDegrees(CurrentRot.Pitch)) > 70.f);

            float SuccessYawError = 0.f; // degrees — 0 means perfectly aligned
            const FVector SuccessLookDir = ResolveDesiredLookDir2D(State.Drone, State, &SuccessYawError);
            const bool bHasCorrectYawInput = !SuccessLookDir.IsNearlyZero();

            float YawErrForJackpotGate = SuccessYawError;
            if (DroneConfig && DroneConfig->JackpotYawGateSmoothingAlpha > KINDA_SMALL_NUMBER)
            {
                const float Sa = FMath::Clamp(DroneConfig->JackpotYawGateSmoothingAlpha, 0.f, 1.f);
                if (State.SmoothedJackpotYawErrorDeg < 0.f)
                {
                    State.SmoothedJackpotYawErrorDeg = SuccessYawError;
                }
                else
                {
                    State.SmoothedJackpotYawErrorDeg = FMath::Lerp(State.SmoothedJackpotYawErrorDeg, SuccessYawError, Sa);
                }
                YawErrForJackpotGate = State.SmoothedJackpotYawErrorDeg;
            }
            else
            {
                State.SmoothedJackpotYawErrorDeg = SuccessYawError;
            }

            const float SuccessYawThresholdStrict = DroneConfig ? DroneConfig->JackpotYawThresholdStrictDeg : 20.f;
            const float SuccessYawThresholdLoose  = DroneConfig ? DroneConfig->JackpotYawThresholdLooseDeg : 30.f;
            float SuccessYawThreshold = (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly)
                ? SuccessYawThresholdLoose : SuccessYawThresholdStrict;

            // bHasCorrectYaw: always true when no LookAt exists, or for Phase1_PositionOnly
            // where yaw is irrelevant — position only.
            // Phase 1 ignores yaw for success; later phases require bounded yaw error.
            bool bHasCorrectYaw = (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly)
                ? true
                : (bHasCorrectYawInput && (YawErrForJackpotGate <= SuccessYawThreshold));

            // Success zone: drone must be within 200 cm of target.
            if (distToTarget < 200.f)
            {
                if (!bIsFlipped)
                {
                    // Eradicate the circling exploit: Drone MUST actively brake and stabilize
                    // beneath a speed threshold scaled with the active limit AND have correct yaw.
                    float ActiveLimitForJackpot = DroneConfig ? DroneConfig->MaxAllowedSpeed : 2000.f;
                    if (State.EpisodeSpeedLimit > 1.f)
                    {
                        ActiveLimitForJackpot = State.EpisodeSpeedLimit;
                    }
                    const float SpeedThreshold = DroneConfig
                        ? FMath::Min(DroneConfig->JackpotSpeedThresholdMaxCm,
                            ActiveLimitForJackpot * DroneConfig->JackpotSpeedLimitFraction)
                        : 250.f;

                    if (State.Drone->GetVelocity().Size() < SpeedThreshold && bHasCorrectYaw)
                    {
                        // SUCCESS BONUSES:
                        // (insideBonus removed: rely entirely on hoverStabilizationReward to prevent infinite wobble-farming)
                        State.TimeInTargetRadius += DeltaTime;
                        
                        float RequiredSuccessTime = DroneConfig ? DroneConfig->JackpotRequiredHoldSeconds : 2.0f;

                        // Jackpot gate: bHasCorrectYaw is redundant here (timer only ticks when true)
                        // but is kept explicit as a safety net against floating-point edge cases.
                        if (State.TimeInTargetRadius > RequiredSuccessTime && bHasCorrectYaw)
                        {
                            const bool bPhase4MovingLookAt = (CurrentTrainingPhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking);
                            const float JackpotCooldown = (DroneConfig && bPhase4MovingLookAt)
                                ? FMath::Max(DroneConfig->PositionJackpotCooldownSec, 0.f)
                                : 0.f;
                            const bool bJackpotOnCooldown = bPhase4MovingLookAt
                                && (State.TimeSinceLastPositionJackpot < JackpotCooldown);

                            if (!bJackpotOnCooldown)
                            {
                                State.PendingReward += DroneConfig
                                    ? DroneConfig->RewardWeights.SuccessJackpotReward
                                    : 150.f;

                                if (DroneConfig && DroneConfig->RewardWeights.TimeEfficiencyRewardScale > 0.f
                                    && !bPhase4MovingLookAt)
                                {
                                    const float MaxEpTime = FMath::Max(DroneConfig->MaxEpisodeTime, 1.f);
                                    const float TimeRatio = FMath::Clamp(State.TimeInEpisode / MaxEpTime, 0.f, 1.f);
                                    const float EfficiencyBonus = DroneConfig->RewardWeights.TimeEfficiencyRewardScale * (1.f - TimeRatio);
                                    State.PendingReward += EfficiencyBonus;
                                }

                                if (bPhase4MovingLookAt)
                                {
                                    State.TimeInTargetRadius = 0.f;
                                    State.TimeSinceLastPositionJackpot = 0.f;
                                }
                                else if (CurrentTrainingPhase == EDroneTrainingPhase::Phase5_ContinuousPatrol)
                                {
                                    State.TimeInTargetRadius = 0.f;
                                    State.TimeSinceLastWaypoint = 0.f;

                                    float RT = FMath::RandRange(MinTargetRadius, MaxTargetRadius);
                                    float ThetaT = FMath::RandRange(0.f, 2.f * PI);
                                    FVector targetOffset(FMath::Cos(ThetaT), FMath::Sin(ThetaT), 0.f);

                                    float RT2 = FMath::RandRange(MinTargetRadius, MaxTargetRadius);
                                    float ThetaT2 = FMath::RandRange(0.f, 2.f * PI);
                                    FVector targetOffset2(FMath::Cos(ThetaT2), FMath::Sin(ThetaT2), 0.f);

                                    FVector NewLookAnchor = State.Drone->GetActorLocation() + (targetOffset * RT);
                                    NewLookAnchor.Z += FMath::RandRange(-800.f, 500.f);
                                    State.EpisodeTarget = NewLookAnchor + (targetOffset2 * RT2);
                                    State.EpisodeTarget.Z += FMath::RandRange(-800.f, 500.f);
                                    const float LookPastDistance = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
                                    State.EpisodeLookAtTarget = ResolveLookPastTarget(State.Drone->GetActorLocation(), State.EpisodeTarget, LookPastDistance);

                                    State.PreviousDistanceToTarget = FVector::Dist(State.Drone->GetActorLocation(), State.EpisodeTarget);
                                    State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
                                    State.Drone->SetCommanderTargetLocation(State.EpisodeTarget);
                                }
                                else
                                {
                                    State.bTerminatedThisTick = true;
                                    State.LastResetReason = "SUCCESS";
                                    if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
                                    else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
                                }
                            }
                            else
                            {
                                State.TimeInTargetRadius = 0.f;
                            }
                        }
                    }
                    else
                    {
                        // Moving too fast OR yaw misaligned — reset hover progress timer so the
                        // drone must hold both conditions simultaneously for the full required time.
                        State.TimeInTargetRadius = 0.f;
                    }
                }
                else
                {
                    State.TimeInTargetRadius = 0.f;
                }
            }
            else
            {
                State.TimeInTargetRadius = 0.f;
            }

            if (distToTarget >= 200.f)
            {
                State.SmoothedJackpotYawErrorDeg = -1.f;
            }
        }

        // --- 6. Regular Execution Flow ---
        if (i == 0 || bDrawAllDebugTargets) // Draw for Agent 0, or all if configured
        {
            FVector DebugTarget = State.EpisodeTarget;
            if (bDrawDebugTarget) 
            {
                float DistToDebugTarget = FVector::Dist(State.Drone->GetActorLocation(), DebugTarget);
                FColor TargetColor = (DistToDebugTarget < 200.f) ? FColor::Orange : FColor::Green;
                DrawDebugSphere(GetWorld(), DebugTarget, 70.f, 12, TargetColor, false, 0.05f);
            }
            if (bDrawDebugSpawn) DrawDebugSphere(GetWorld(), State.SpawnLocation, 70.f, 12, FColor::Blue, false, 0.05f);

            if (bDrawDebugLookAt && State.bUseEpisodeLookAt)
            {
                DrawDebugSphere(GetWorld(), State.EpisodeLookAtTarget, 40.f, 12, FColor::Cyan, false, 0.05f);
                DrawDebugLine(GetWorld(), State.Drone->GetActorLocation(), State.EpisodeLookAtTarget, FColor::Cyan, false, 0.05f, 0, 3.0f);
            }

            if (bDrawDebugDroneRadius)
            {
                float radiusToDraw = DroneConfig ? DroneConfig->DroneRadius : 200.f;
                DrawDebugSphere(GetWorld(), State.Drone->GetActorLocation(), radiusToDraw, 16, FColor::Yellow, false, 0.05f);
            }
        }
    } // End Agent loop
    RLStepTimer += DeltaTime;
    if (RLStepTimer >= RLStepInterval)
    {
        float ElapsedRLTime = RLStepTimer;
        RLStepTimer = 0.f;

        // ALWAYS ComputeReward BEFORE RunTraining/RunInference so that Agent memory captures
        // the very final exact Discrete payout BEFORE the Trainer terminates their episode on this tick!
        ComputeReward(ElapsedRLTime);

        if (bIsTraining && PPOTrainer && TrainingEnvironment)
        {
            FLearningAgentsPPOTrainingSettings TrainingSettings;
            if (bUseGPUTraining) { TrainingSettings.Device = ELearningAgentsTrainingDevice::GPU; }
            else { TrainingSettings.Device = ELearningAgentsTrainingDevice::CPU; }

            // Enable PyTorch-side ONNX snapshots as a secondary backup layer.
            // UE 5.7 removed SnapshotDirectory from FLearningAgentsPPOTrainingSettings —
            // the framework writes to its own Intermediate path automatically.
            // Primary persistence is our SavePolicyToAsset() → Saved/DroneTraining/PolicyNet.onnx.
            TrainingSettings.bSaveSnapshots = true;
            TrainingSettings.IterationsPerSnapshot = 500;
            
            TrainingSettings.bUseTensorboard = true;

            PPOTrainer->RunTraining(TrainingSettings);

            // Check for failure during communications
            if (PPOTrainer->HasTrainingFailed())
            {
                bIsTraining = false;
                return;
            }
        }
        else if (Policy)
        {
            // ActionNoiseScale=0.0f: Deterministic inference.
            // Scale=1.0 (default) adds full Gaussian noise that constantly perturbs
            // velocity above the 250cm/s hover threshold, preventing the jackpot
            // timer from accumulating even when the drone is inside the target zone.
            Policy->RunInference(0.0f);
        }
    }

    TelemetryPrintTimer += DeltaTime;
    if (TelemetryPrintTimer >= 5.0f)
    {
        TelemetryPrintTimer = 0.f;
        float ActiveAvg = 0.f;
        int32 ValidDrones = 0;
        float AvgProgressPerSec = 0.f;
        float AvgYawRateDegPerSec = 0.f;
        float AvgTargetTerm = 0.f;
        float AvgHoverTerm = 0.f;
        float AvgSpinTerm = 0.f;
        float AvgSensorTerm = 0.f;
        float AvgTiltDeg = 0.f;
        float AvgYawErrorDeg = 0.f;
        float AvgActionEffort = 0.f;
        float AvgActionDelta = 0.f;
        float AvgRecoverySignal = 0.f;
        float AvgOrientationJitter = 0.f;
        float AvgHeadingDriftPenalty = 0.f;
        float AvgSpeedDeficitPenalty = 0.f;
        float AvgOverspeedPenalty = 0.f;
        float AvgDesiredThrottle = 0.f;
        float AvgCurrentThrottle = 0.f;
        float AvgDesiredGimbal = 0.f;
        float AvgCurrentGimbal = 0.f;
        float AvgDesiredPitchGimbal = 0.f;
        float AvgCurrentPitchGimbal = 0.f;
        for (const FDroneTrainingState& State : ActiveDrones)
        {
            if (State.Drone)
            {
                ActiveAvg += State.EpisodeReward;
                AvgProgressPerSec += State.LastProgressPerSec;
                AvgYawRateDegPerSec += State.LastYawRateDegPerSec;
                AvgTargetTerm += State.LastTargetTerm;
                AvgHoverTerm += State.LastHoverTerm;
                AvgSpinTerm += State.LastSpinTerm;
                AvgSensorTerm += State.LastSensorTerm;
                AvgTiltDeg += State.LastTiltDeg;
                AvgYawErrorDeg += State.LastYawErrorDeg;
                AvgActionEffort += State.LastActionEffort;
                AvgActionDelta += State.LastActionDelta;
                AvgRecoverySignal += State.LastRecoverySignal;
                AvgOrientationJitter += State.LastOrientationJitter;
                AvgHeadingDriftPenalty += State.LastHeadingDriftPenalty;
                AvgSpeedDeficitPenalty += State.LastSpeedDeficitPenalty;
                AvgOverspeedPenalty += State.LastOverspeedPenalty;
                if (State.Drone->MovementComp)
                {
                    AvgDesiredThrottle += State.Drone->MovementComp->GetAverageAbsDesiredThrottle();
                    AvgCurrentThrottle += State.Drone->MovementComp->GetAverageAbsCurrentThrottle();
                    AvgDesiredGimbal += State.Drone->MovementComp->GetAverageAbsDesiredGimbal();
                    AvgCurrentGimbal += State.Drone->MovementComp->GetAverageAbsCurrentGimbal();
                    AvgDesiredPitchGimbal += State.Drone->MovementComp->GetAverageAbsDesiredPitchGimbal();
                    AvgCurrentPitchGimbal += State.Drone->MovementComp->GetAverageAbsCurrentPitchGimbal();
                }
                ValidDrones++;
            }
        }
        if (ValidDrones > 0)
        {
            ActiveAvg /= (float)ValidDrones;
            AvgProgressPerSec /= (float)ValidDrones;
            AvgYawRateDegPerSec /= (float)ValidDrones;
            AvgTargetTerm /= (float)ValidDrones;
            AvgHoverTerm /= (float)ValidDrones;
            AvgSpinTerm /= (float)ValidDrones;
            AvgSensorTerm /= (float)ValidDrones;
            AvgTiltDeg /= (float)ValidDrones;
            AvgYawErrorDeg /= (float)ValidDrones;
            AvgActionEffort /= (float)ValidDrones;
            AvgActionDelta /= (float)ValidDrones;
            AvgRecoverySignal /= (float)ValidDrones;
            AvgOrientationJitter /= (float)ValidDrones;
            AvgHeadingDriftPenalty /= (float)ValidDrones;
            AvgSpeedDeficitPenalty /= (float)ValidDrones;
            AvgOverspeedPenalty /= (float)ValidDrones;
            AvgDesiredThrottle /= (float)ValidDrones;
            AvgCurrentThrottle /= (float)ValidDrones;
            AvgDesiredGimbal /= (float)ValidDrones;
            AvgCurrentGimbal /= (float)ValidDrones;
            AvgDesiredPitchGimbal /= (float)ValidDrones;
            AvgCurrentPitchGimbal /= (float)ValidDrones;
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] AvgReward=%.2f Curriculum=%d Progress=%.1fcm/s YawRate=%.1fdeg/s YawErr=%.1fdeg Tilt=%.1fdeg Effort=%.3f Delta=%.3f Recovery=%.2f Target=%.3f Hover=%.3f Spin=%.3f Sensor=%.3f"),
                ActiveAvg, (int32)CurrentTrainingPhase + 1, AvgProgressPerSec, AvgYawRateDegPerSec, AvgYawErrorDeg, AvgTiltDeg, AvgActionEffort, AvgActionDelta, AvgRecoverySignal, AvgTargetTerm, AvgHoverTerm, AvgSpinTerm, AvgSensorTerm);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] OrientationJitter=%.4f (weight=%.3f)"),
                AvgOrientationJitter, DroneConfig ? DroneConfig->RewardWeights.OrientationJitterPenaltyFactor : 0.f);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] HeadingDrift=%.4f (weight=%.3f)"),
                AvgHeadingDriftPenalty, DroneConfig ? DroneConfig->RewardWeights.HeadingDriftPenaltyFactor : 0.f);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] Actuator AvgAbs DesiredThrottle=%.3f CurrentThrottle=%.3f DesiredYawGimb=%.3f CurrentYawGimb=%.3f DesiredPitchGimb=%.3f CurrentPitchGimb=%.3f"),
                AvgDesiredThrottle, AvgCurrentThrottle, AvgDesiredGimbal, AvgCurrentGimbal, AvgDesiredPitchGimbal, AvgCurrentPitchGimbal);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] SpeedDeficitPenalty=%.4f (weight=%.3f)"),
                AvgSpeedDeficitPenalty, DroneConfig ? DroneConfig->RewardWeights.SpeedDeficitPenaltyFactor : 0.f);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] OverspeedPenalty=%.4f (weight=%.3f)"),
                AvgOverspeedPenalty, DroneConfig ? DroneConfig->RewardWeights.OverspeedSoftPenaltyFactor : 0.f);

            if (Interactor)
            {
                UE_LOG(LogTemp, Warning, TEXT("[Drone AI RawActions] %s | ObsNaN=%lld ObsClamped=%lld"),
                    *Interactor->GetRawActionDiagnosticsSummary(),
                    Interactor->GetTotalNonFiniteObservationCount(),
                    Interactor->GetTotalClampedObservationCount());
            }
            const FDroneTrainingState* DiagnosticState = nullptr;
            for (const FDroneTrainingState& Candidate : ActiveDrones)
            {
                if (Candidate.Drone && Candidate.Drone->MovementComp)
                {
                    DiagnosticState = &Candidate;
                    break;
                }
            }

            if (DiagnosticState)
            {
                const FString MovementSig = DiagnosticState->Drone->MovementComp->GetThrusterOrderSignature();
                const FString CanonicalSig = BuildSortedThrusterSignature(DiagnosticState->Drone);
                if (!MovementSig.Equals(CanonicalSig, ESearchCase::CaseSensitive))
                {
                    UE_LOG(LogTemp, Error, TEXT("[ThrusterOrderMismatch] Agent=%d Move=[%s] Canonical=[%s]"),
                        DiagnosticState->AgentId, *MovementSig, *CanonicalSig);
                }
                else
                {
                    UE_LOG(LogTemp, Warning, TEXT("[ThrusterOrderOK] Agent=%d Slots=%s"),
                        DiagnosticState->AgentId, *MovementSig);
                }
            }
            // Note: Legacy unordered check replaced by fixed 4-slot signature above.
            else
            {
                UE_LOG(LogTemp, Warning, TEXT("[ThrusterOrderCheckSkipped] No valid drone+movement state for this telemetry tick."));
            }
        }
    }
}

float ADroneTrainingManager::GetLastStepReward(int32 AgentId) const
{
    for (const FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId) return State.LastStepReward;
    }
    return 0.f;
}

ELearningAgentsCompletion ADroneTrainingManager::GetCurrentCompletion(int32 AgentId) const
{
    for (const FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId) return State.CurrentCompletion;
    }
    return ELearningAgentsCompletion::Running;
}

const TArray<float>& ADroneTrainingManager::GetPreviousAction(int32 AgentId) const
{
    static TArray<float> EmptyAction;
    for (const FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId) return State.PreviousAction;
    }
    return EmptyAction;
}

FVector ADroneTrainingManager::GetPreviousVelocity(int32 AgentId) const
{
    for (const FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId) return State.PreviousVelocity;
    }
    return FVector::ZeroVector;
}

bool ADroneTrainingManager::GetTrainingNavigationForObs(int32 AgentId, FVector& OutTargetWorld, FVector& OutLookAtWorld,
    bool& bOutExplicitLookAt, float& OutEpisodeSpeedLimitCmSec) const
{
    for (const FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId != AgentId || State.Drone == nullptr)
        {
            continue;
        }
        OutTargetWorld          = State.EpisodeTarget;
        OutLookAtWorld          = State.EpisodeLookAtTarget;
        bOutExplicitLookAt      = State.bUseEpisodeLookAt;
        OutEpisodeSpeedLimitCmSec = State.EpisodeSpeedLimit;
        return true;
    }
    return false;
}

float ADroneTrainingManager::GetMaxAllowedSpeedForObs() const
{
    return DroneConfig ? DroneConfig->MaxAllowedSpeed : 2000.f;
}

void ADroneTrainingManager::ResetAgent(int32 AgentId, FString Reason)
{
    if (!GetWorld() || !DroneClass) return;

    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId)
        {
            // CRITICAL FIX (inference mode jackpot loss):
            // PendingReward is flushed here before clearing so the +150 jackpot (set in the drone
            // loop via 'continue' before ComputeReward runs) is counted in inference mode.
            // In training mode PPO calls ResetAgent after ComputeReward, so PendingReward is
            // already 0 here — this is a safe no-op.
            State.EpisodeReward += State.PendingReward; // flush any unprocessed discrete payouts

            FString FinalReason = Reason;
            if (Reason == "ENVIRONMENT REQUESTED RESET" && State.LastResetReason != "None")
            {
                FinalReason = State.LastResetReason;
            }
            State.LastCompletedEpisodeReason = FinalReason;
            State.LastCompletedEpisodeReward = State.EpisodeReward;
            State.LastCompletedEpisodeDurationSec = State.TimeInEpisode;

            if (!Reason.Equals(TEXT("INITIAL SPAWN"), ESearchCase::CaseSensitive))
            {
                RollingEpisodeRewards.Add(State.EpisodeReward);
                RollingEpisodeSuccesses.Add(FinalReason.Equals(TEXT("SUCCESS"), ESearchCase::CaseSensitive) ? 1 : 0);
                if (RollingEpisodeRewards.Num() > RollingWindowCapacity)
                {
                    RollingEpisodeRewards.RemoveAt(0);
                }
                if (RollingEpisodeSuccesses.Num() > RollingWindowCapacity)
                {
                    RollingEpisodeSuccesses.RemoveAt(0);
                }
            }

            if (State.AgentId == 0)
            {
                UE_LOG(LogTemp, Warning,
                    TEXT("[Agent 0] Episode done | Reason: %s | Reward: %.1f | Time: %.1fs | Detach: %d | 3D: %.0f XY: %.0f ZErr: %.0f"),
                    *FinalReason,
                    State.EpisodeReward,
                    State.TimeInEpisode,
                    State.bEpisodeStartedWithDetach ? 1 : 0,
                    State.Last3DDistToTargetCm,
                    State.LastXYDistToTargetCm,
                    State.LastAbsZErrorCm);
            }

            TotalAccumulatedReward += State.EpisodeReward;
            TotalCompletedEpisodes += 1;

            // Obstacle re-randomisation: deferred until ALL agents are safely at their spawn points.
            // We arm a flag here so the Tick loop can force-truncate any still-flying agents
            // and prevent pillars from teleporting into drones mid-episode.
            if (ObstacleSpawner && EpisodesPerObstacleRespawn > 0
                && (TotalCompletedEpisodes % EpisodesPerObstacleRespawn) == 0
                && !bPendingObstacleRespawn)
            {
                bPendingObstacleRespawn      = true;
                DronesResetAfterRespawnPending = 0;
                TotalDronesAtRespawnTrigger    = ActiveDrones.Num();
                UE_LOG(LogTemp, Warning,
                    TEXT("[ObstacleSpawner] Respawn queued — waiting for %d drones to reach spawn points."),
                    TotalDronesAtRespawnTrigger);
            }

            State.EpisodeReward = 0.f;
            State.TimeInEpisode = 0.f;
            State.TimeSinceReset = 0.f;
            State.TimeInTargetRadius = 0.f;
            State.TimeSinceLastWaypoint = 0.f;
            State.TimeAtLowSpeed = 0.f;
            State.TimeFlipped = 0.f;
            State.TimeHighYawSpin = 0.f;
            State.TimeWithoutProgress = 0.f;
            State.BestDistanceToTarget = BIG_NUMBER;
            State.BestAbsZErrorCm = -1.f;
            State.PreviousAbsZErrorCm = -1.f;
            State.LastAbsZErrorCm = 0.f;
            State.LastXYDistToTargetCm = 0.f;
            State.Last3DDistToTargetCm = 0.f;
            State.bEpisodeStartedWithDetach = false;
            State.LastAltitudeProgressReward = 0.f;
            State.bRecentlyReset = true;
            State.bCrashed = false;
            State.CurrentCompletion = ELearningAgentsCompletion::Running;
            State.PendingReward = 0.f;
            State.LastStepReward = 0.f;
            State.LastProgressPerSec = 0.f;
            State.LastYawRateDegPerSec = 0.f;
            State.LastTargetTerm = 0.f;
            State.LastHoverTerm = 0.f;
            State.LastSpinTerm = 0.f;
            State.LastSensorTerm = 0.f;
            State.LastTiltDeg = 0.f;
            State.LastYawErrorDeg = 0.f;
            State.LastActionEffort = 0.f;
            State.LastActionDelta = 0.f;
            State.LastRecoverySignal = 0.f;
            State.LastOrientationJitter = 0.f;
            State.LastHeadingDriftPenalty = 0.f;
            State.LastSpeedDeficitPenalty = 0.f;
            State.LastOverspeedPenalty = 0.f;
            State.LastSpeedTrackingReward = 0.f;
            State.LastTiltExcessPenalty = 0.f;
            State.LastAltitudeProgressReward = 0.f;
            State.SmoothedJackpotYawErrorDeg = -1.f;
            {
                const FRotator R = State.Drone ? State.Drone->GetActorRotation() : FRotator::ZeroRotator;
                State.PreviousSinPitch = FMath::Sin(FMath::DegreesToRadians(R.Pitch));
                State.PreviousSinRoll = FMath::Sin(FMath::DegreesToRadians(R.Roll));
                State.PreviousYawDeg = R.Yaw;
            }
            State.LastResetReason = "None";
            State.ActiveDisturbanceType = NAME_None;
            State.DisturbanceTimestampSec = -1.f;
            State.DisturbanceSlotIndex = INDEX_NONE;
            State.TimeInStableRecoveryEnvelopeSec = 0.f;
            State.RecoveryDurationSec = -1.f;
            State.bDisturbanceActive = false;
            State.bRecoveredFromDisturbance = false;
            State.bHoverFeasibleAfterFailure = true;

            const float InitialTrim = (State.Drone && State.Drone->MovementComp)
                ? State.Drone->MovementComp->ComputeHoverTrimThrottle()
                : 0.5f;
            const bool bUseResidual = UseHoverTrimResidualActionsForControl();
            State.PreviousAction = FDroneControlContract::GetNeutralPreviousActionArray(InitialTrim, bUseResidual);
            State.CurrentAction = State.PreviousAction;
            State.RawPolicyAction = State.PreviousAction;
            State.AppliedActuatorAction = FDroneControlContract::GetNeutralAppliedActionArray(InitialTrim);
            State.LatestObservation.Init(0.f, DroneSchemaConstants::ObservationDim);
            State.PreviousVelocity = FVector::ZeroVector;

            // --- OBSTACLE RESPAWN DRAIN COUNTER ---
            // Count this agent as safely reset. When all agents have drained, it's guaranteed
            // that no drone is mid-flight and pillars can be safely repositioned.
            if (bPendingObstacleRespawn)
            {
                DronesResetAfterRespawnPending++;
                if (DronesResetAfterRespawnPending >= TotalDronesAtRespawnTrigger)
                {
                    if (ObstacleSpawner)
                    {
                        ObstacleSpawner->RespawnObstacles();
                        UE_LOG(LogTemp, Warning,
                            TEXT("[ObstacleSpawner] All %d drones reset — obstacle layout randomised."),
                            TotalDronesAtRespawnTrigger);
                    }
                    bPendingObstacleRespawn      = false;
                    DronesResetAfterRespawnPending = 0;
                    TotalDronesAtRespawnTrigger    = 0;
                }
            }

            float R = FMath::RandRange(0.f, MaxTargetRadius);
            float Theta = FMath::RandRange(0.f, 2.f * PI);
            
            // Phase 3: large vertical scatter (±600) for full 3D decoupling.
            // Phase 1/2: allow drone to spawn noticeably higher (biased upward) so descending
            //   to below-altitude targets is a common, meaningful experience.
            float SpawnZOffset = 0.f;
            if (CurrentTrainingPhase == EDroneTrainingPhase::Phase3_FullDecoupling)
                SpawnZOffset = FMath::RandRange(-600.f, 600.f);
            else if (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly
                  || CurrentTrainingPhase == EDroneTrainingPhase::Phase2_FixedYaw)
                SpawnZOffset = FMath::RandRange(-100.f, 400.f); // biased upward: more room to descend
            FVector Offset(R * FMath::Cos(Theta), R * FMath::Sin(Theta), SpawnZOffset);

            // In Phase 5, the drone MUST spawn precisely at the validated NavMesh spawn 
            // location (the blue sphere) generated during initialization. Randomly offsetting 
            // the spawn point here will throw it off the NavMesh and into walls.
            // ADDED: Give it a slight aerial lift so it doesn't instantly trigger the Floor Scraping > 0.9 penalty!
            if (CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor)
            {
                Offset = FVector(0.f, 0.f, 200.f); 
            }
            
            if (State.Drone)
            {
                // CRITICAL: Hard-clear all stale pilot commander state BEFORE assigning new episode targets.
                // This prevents previous-session world-space vectors from leaking into observations,
                // which was causing the drone to fly toward nonexistent targets after PIE restart.
                State.Drone->ResetCommanderState();

                // --- RANDOMISED SPEED LIMIT CURRICULUM ---
                // Only active from Phase 2 onwards. Phase 1 drones are still learning basic
                // stabilisation; random speed limits cause the soft-brake to destabilise a
                // fresh network and destabilize before the drone reaches the target zone.
                State.EpisodeSpeedLimit = 0.f;
                const bool bSpeedLimitPhase = (CurrentTrainingPhase != EDroneTrainingPhase::Phase1_PositionOnly);
                if (bSpeedLimitPhase && DroneConfig && DroneConfig->MinTrainingSpeedLimit > 0.f && DroneConfig->MaxAllowedSpeed > DroneConfig->MinTrainingSpeedLimit)
                {
                    // 30% chance: unconstrained episode  |  70% chance: random limit in [Min, Max]
                    if (FMath::FRand() < 0.70f)
                    {
                        float SampleMax = DroneConfig->MaxAllowedSpeed;
                        if (CurrentTrainingPhase == EDroneTrainingPhase::Phase2_FixedYaw)
                        {
                            SampleMax = FMath::Min(SampleMax, GetPhase2MaxSampledSpeedLimitCm(DroneConfig));
                        }
                        SampleMax = FMath::Max(SampleMax, DroneConfig->MinTrainingSpeedLimit);
                        State.EpisodeSpeedLimit = FMath::RandRange(DroneConfig->MinTrainingSpeedLimit, SampleMax);
                        State.Drone->SetCommanderSpeedLimit(State.EpisodeSpeedLimit);
                    }
                    // else: leave at 0 — observations will be {0, 0}, NN learns "no limit" context
                }

                const bool bCalmPhase1 = (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly)
                    && (!DroneConfig || DroneConfig->bEnforceCalmPhase1Baseline);
                const float MaxCalmTilt = DroneConfig ? DroneConfig->BaselinePhase1MaxSpawnTiltDeg : 5.f;
                const float SpawnTiltMax = DroneConfig
                    ? FMath::Max(DroneConfig->MaxAllowedTiltDeg - 5.f, 15.f)
                    : 30.f;
                auto GetBiModalRandomTilt = [SpawnTiltMax]() -> float {
                    const float Magnitude = FMath::RandRange(15.f, SpawnTiltMax);
                    return FMath::RandBool() ? Magnitude : -Magnitude;
                };

                const float RandomPitch = bCalmPhase1 ? FMath::RandRange(-MaxCalmTilt, MaxCalmTilt) : GetBiModalRandomTilt();
                const float RandomRoll  = bCalmPhase1 ? FMath::RandRange(-MaxCalmTilt, MaxCalmTilt) : GetBiModalRandomTilt();
                const float RandomYaw   = FMath::RandRange(0.f, 360.f);
                const FRotator SpawnRotation(RandomPitch, RandomYaw, RandomRoll);

                State.Drone->SetActorLocationAndRotation(State.SpawnLocation + Offset, SpawnRotation, false, nullptr, ETeleportType::TeleportPhysics);
                if (UPrimitiveComponent* PhysComp = State.Drone->GetPhysicsBody())
                {
                    PhysComp->SetPhysicsLinearVelocity(bCalmPhase1 ? FVector::ZeroVector : FVector(0.f, 0.f, -50.f));
                    PhysComp->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
                }

                // Forcefully silence BT on training drones — navigation/look-at come from Episode* state only.
                if (AAIController* AI = Cast<AAIController>(State.Drone->GetController()))
                {
                    if (AI->GetBrainComponent())
                    {
                        AI->GetBrainComponent()->StopLogic("Training Environment Override");
                    }
                }

                if (State.Drone->MovementComp)
                {
                    State.Drone->MovementComp->ResetMovementState();
                    const float ResetTrim = State.Drone->MovementComp->ComputeHoverTrimThrottle(&State.bHoverFeasibleAfterFailure);
                    State.PreviousAction = FDroneControlContract::GetNeutralPreviousActionArray(ResetTrim, UseHoverTrimResidualActionsForControl());
                    State.CurrentAction = State.PreviousAction;
                    State.RawPolicyAction = State.PreviousAction;
                    State.AppliedActuatorAction = FDroneControlContract::GetNeutralAppliedActionArray(ResetTrim);
                }

                // Optional curriculum: start some episodes with a detached thruster (disabled in calm Phase 1).
                const bool bPhase1 = (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly);
                const bool bAllowStartDetach = DroneConfig
                    && DroneConfig->StartWithDetachedThrusterChance > 0.f
                    && (!bPhase1 || (DroneConfig->bAllowStartDetachInPhase1 && !DroneConfig->bEnforceCalmPhase1Baseline));

                State.bEpisodeStartedWithDetach = false;
                if (bAllowStartDetach && FMath::FRand() < DroneConfig->StartWithDetachedThrusterChance && State.Drone->MovementComp)
                {
                    TArray<int32> HealthySlots;
                    for (int32 SlotIdx = 0; SlotIdx < DroneSchemaConstants::NumThrusterSlots; ++SlotIdx)
                    {
                        UThrusterComponent* Thr = State.Drone->MovementComp->GetThrusterBySlotIndex(SlotIdx);
                        if (Thr && Thr->IsOperational())
                        {
                            HealthySlots.Add(SlotIdx);
                        }
                    }

                    if (HealthySlots.Num() > 0)
                    {
                        const int32 ChosenSlot = HealthySlots[FMath::RandRange(0, HealthySlots.Num() - 1)];
                        UThrusterComponent* FailThr = State.Drone->MovementComp->GetThrusterBySlotIndex(ChosenSlot);
                        if (FailThr)
                        {
                            FailThr->DetachAndFall();
                            State.bEpisodeStartedWithDetach = true;
                            State.bDisturbanceActive = true;
                            State.ActiveDisturbanceType = TEXT("ThrusterDetach");
                            State.DisturbanceTimestampSec = 0.f;
                            State.DisturbanceSlotIndex = ChosenSlot;
                            State.Drone->MovementComp->ComputeHoverTrimThrottle(&State.bHoverFeasibleAfterFailure);

                            if (State.AgentId == 0)
                            {
                                UE_LOG(LogTemp, Warning, TEXT("[Training] StartDetachedThruster: detached slot %s (%s)"),
                                    *FDroneControlContract::SlotToShortName(FDroneControlContract::IndexToSlot(ChosenSlot)).ToString(),
                                    *FailThr->GetName());
                            }
                        }
                    }
                }
            }

            // Episode look-at flag: off in Phase 1 until optional roll (below); on for Phase 2+.
            State.bUseEpisodeLookAt = (CurrentTrainingPhase != EDroneTrainingPhase::Phase1_PositionOnly);
            
            switch (CurrentTrainingPhase)
            {
                case EDroneTrainingPhase::Phase1_PositionOnly:
                    break;
                case EDroneTrainingPhase::Phase2_FixedYaw:
                    // Static North yaw reference but now with vertical range so the drone
                    // learns to face north while also reaching targets at different altitudes.
                    // LookAt stays in the XZ forward plane (no YAW change) but Z is varied.
                    State.EpisodeLookAtTarget = State.SpawnLocation + Offset + FVector(1000.f, 0.f, 0.f);
                    State.EpisodeLookAtTarget.Z += FMath::RandRange(-600.f, 400.f); // below-biased
                    break;
                case EDroneTrainingPhase::Phase3_FullDecoupling:
                {
                    // Phase 3 — Full Decoupling: strongly diversify verticality so the agent
                    // cannot rely on near-planar navigation. The LookAt point is placed at a
                    // random XY orbit AND a large random altitude above/below the spawn.
                    // Downward range is larger than upward to ensure below-drone experience.
                    float L_RT = FMath::RandRange(0.f, MaxTargetRadius);
                    float L_Theta = FMath::RandRange(0.f, 2.f * PI);
                    FVector L_TargetOffset(FMath::Cos(L_Theta), FMath::Sin(L_Theta), 0.f);
                    State.EpisodeLookAtTarget = State.SpawnLocation + Offset + L_TargetOffset * L_RT;
                    State.EpisodeLookAtTarget.Z += FMath::RandRange(-1800.f, 1200.f); // down-biased
                    break;
                }
                case EDroneTrainingPhase::Phase4_MovingLookAtTracking:
                case EDroneTrainingPhase::Phase5_ContinuousPatrol:
                {
                    float L_RT = FMath::RandRange(0.f, MaxTargetRadius);
                    float L_Theta = FMath::RandRange(0.f, 2.f * PI);
                    FVector L_TargetOffset(FMath::Cos(L_Theta), FMath::Sin(L_Theta), 0.f);
                    State.EpisodeLookAtTarget = State.SpawnLocation + Offset + L_TargetOffset * L_RT;
                    State.EpisodeLookAtTarget.Z += FMath::RandRange(-800.f, 500.f);
                    break;
                }
                case EDroneTrainingPhase::Phase6_NavMeshCorridor:
                {
                    // NavMesh waypoints drive both target and LookAt — initialised below.
                    // bUseEpisodeLookAt stays true so the observation Interactor always has a
                    // valid LookAt direction even before the first waypoint kicks in.
                    State.bUseEpisodeLookAt = true;
                    break;
                }
                default:
                    break;
            }
            
            float RT = FMath::RandRange(MinTargetRadius, MaxTargetRadius);
            float ThetaT = FMath::RandRange(0.f, 2.f * PI);
            FVector targetOffset(FMath::Cos(ThetaT), FMath::Sin(ThetaT), 0.f);
            
            if (CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor)
            {
                // Phase 5: generate a validated NavMesh path from this spawn location.
                // The waypoints replace EpisodeTarget / EpisodeLookAtTarget coordinates.
                State.NavWaypoints.Empty();
                State.CurrentNavWaypointIndex = 0;
                State.TimeSinceNavWaypoint    = 0.f;
                State.bNavHasInterpolatedTarget = false;
                State.NavInterpolatedTarget    = State.Drone ? State.Drone->GetActorLocation() : State.SpawnLocation;

                State.NavWaypoints = FindValidNavWaypoints(State.SpawnLocation);

                if (State.NavWaypoints.Num() >= 2)
                {
                    State.CurrentNavWaypointIndex = 1;  // index 0 = start point, skip it
                    State.EpisodeTarget           = State.NavWaypoints[1];
                    const int32 LookAheadIdx       = FMath::Min(2, State.NavWaypoints.Num() - 1);
                    const FVector NavLookAnchor    = State.NavWaypoints[LookAheadIdx];
                    const float LookPastDistance   = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
                    State.EpisodeLookAtTarget      = ResolveLookPastTarget(State.EpisodeTarget, NavLookAnchor, LookPastDistance);
                }
                else
                {
                    // NavMesh query failed — place a simple close-range target as safe fallback
                    State.EpisodeTarget      = State.SpawnLocation + FVector(500.f, 0.f, 0.f);
                    const float LookPastDistance = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
                    State.EpisodeLookAtTarget = ResolveLookPastTarget(State.SpawnLocation, State.EpisodeTarget, LookPastDistance);
                    UE_LOG(LogTemp, Warning, TEXT("[Phase5] ResetAgent %d: no NavMesh path — using fallback target."), AgentId);
                }

                // NavInterpolatedTarget starts at the drone's current position so the
                // first commanded target doesn't teleport.
                State.NavInterpolatedTarget     = State.Drone ? State.Drone->GetActorLocation() : State.SpawnLocation;
                State.bNavHasInterpolatedTarget = true;
            }
            else if (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly)
            {
                State.EpisodeTarget = State.SpawnLocation + Offset + targetOffset * RT;
                // Phase 1 now includes meaningful vertical range so the drone builds
                // experience descending to below-altitude targets, not just planar XY nav.
                // Range is down-biased: [-600, 300] relative to the drone's spawn Z.
                // At SpawnHeight=400 + SpawnZOffset up to 400, drone can be at Z=800;
                // target can go as low as 800-600=200 → well below, or up to 800+300=1100.
                State.EpisodeTarget.Z += FMath::RandRange(-600.f, 300.f);
                const float LookPastDistance = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
                const FVector SpawnLocForYaw = State.SpawnLocation + Offset;
                State.EpisodeLookAtTarget = ResolveLookPastTarget(SpawnLocForYaw, State.EpisodeTarget, LookPastDistance);
            }
            else
            {
                // Orbit Curriculum: Movement Target strictly orbits the designated LookAt Target
                State.EpisodeTarget = State.EpisodeLookAtTarget + targetOffset * RT;
                // Downward bias applied to all phases so below-drone targets are common.
                if (CurrentTrainingPhase == EDroneTrainingPhase::Phase3_FullDecoupling
                    || CurrentTrainingPhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking)
                {
                    State.EpisodeTarget.Z += FMath::RandRange(-1800.f, 1500.f);
                }
                else
                {
                    State.EpisodeTarget.Z += FMath::RandRange(-800.f, 500.f);
                }
            }

            float MinHeightAboveManager = 200.0f;
            float ManagerFloorZ = GetActorLocation().Z;
            if (State.EpisodeTarget.Z < ManagerFloorZ + MinHeightAboveManager)
            {
                State.EpisodeTarget.Z = ManagerFloorZ + MinHeightAboveManager;
            }

            if (CurrentTrainingPhase != EDroneTrainingPhase::Phase6_NavMeshCorridor
                && CurrentTrainingPhase != EDroneTrainingPhase::Phase2_FixedYaw
                && CurrentTrainingPhase != EDroneTrainingPhase::Phase4_MovingLookAtTracking)
            {
                const float LookPastDistance = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
                const FVector SpawnLocForYaw = State.SpawnLocation + Offset;
                State.EpisodeLookAtTarget = ResolveLookPastTarget(SpawnLocForYaw, State.EpisodeTarget, LookPastDistance);
            }
            
            // Phases 1-5: Training space is empty (no floor mesh) — no Z floor clamp needed.
            // The LostDistance check below already prevents targets spawning absurdly far away.

            // CRITICAL FIX 2: Instant Over-Bounce Death Anomaly (Reward -5.12)
            // Randomly stacking the LookAt Radius and Target Radius generated spawned distances up to 3000 units.
            // If this broke the user's config "LostDistance" (e.g. 2500) limit, it triggered an instant neural net termination!
            // Phase 5 is exempt — waypoints are already range-bounded by NavDestinationRadius.
            if (CurrentTrainingPhase != EDroneTrainingPhase::Phase6_NavMeshCorridor)
            {
                float InitialDist = FVector::Dist(State.SpawnLocation + Offset, State.EpisodeTarget);
                float SafeMaxDist = DroneConfig ? DroneConfig->LostDistance * 0.9f : 2000.f;
                if (InitialDist > SafeMaxDist)
                {
                    FVector SafeDir = (State.EpisodeTarget - (State.SpawnLocation + Offset)).GetSafeNormal();
                    State.EpisodeTarget = (State.SpawnLocation + Offset) + (SafeDir * SafeMaxDist);
                }
            }
            
            // Set initial state distance using episode target only (commander overrides are unused in training).
            State.PreviousDistanceToTarget = FVector::Dist(State.Drone->GetActorLocation(), State.EpisodeTarget);
            
            // Optional: mirror episode vectors on the pawn for debug/BP tooling; RL observations read FDroneTrainingState via GetTrainingNavigationForObs.
            if (State.Drone) 
            {
                State.Drone->SetCommanderTargetLocation(State.EpisodeTarget);

                if (CurrentTrainingPhase != EDroneTrainingPhase::Phase1_PositionOnly)
                {
                    State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
                }
                else
                {
                    const float Chance = DroneConfig ? FMath::Clamp(DroneConfig->Phase1ExplicitLookAtChance, 0.f, 1.f) : 0.5f;
                    if (FMath::FRand() < Chance)
                    {
                        State.bUseEpisodeLookAt = true;
                        State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
                    }
                    else
                    {
                        State.bUseEpisodeLookAt = false;
                        State.Drone->ClearCommanderLookAtTarget();
                    }
                }
            }

            if (CurrentTrainingPhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking)
            {
                const float MoveSpeed = DroneConfig ? DroneConfig->LookAtMoveSpeedCmSec : 450.f;
                const float RetargetInterval = DroneConfig ? DroneConfig->LookAtRetargetIntervalSec : 2.5f;
                FVector MoveDir(FMath::FRandRange(-1.f, 1.f), FMath::FRandRange(-1.f, 1.f), 0.f);
                MoveDir = MoveDir.GetSafeNormal2D();
                if (MoveDir.IsNearlyZero())
                {
                    MoveDir = FVector(1.f, 0.f, 0.f);
                }
                State.EpisodeLookAtVelocity = MoveDir * MoveSpeed;
                State.TimeUntilLookAtRetarget = RetargetInterval;
                State.TimeSinceLastPositionJackpot = 0.f;
                State.LastLookAtTrackingTerm = 0.f;
                if (State.Drone)
                {
                    State.EpisodeLookAtTarget.Z = State.Drone->GetActorLocation().Z;
                    State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
                }
            }

            break;
        }
    }
}

void ADroneTrainingManager::UpdatePhase4LookAt(FDroneTrainingState& State, float DeltaTime)
{
    if (!State.Drone || !DroneConfig)
    {
        return;
    }

    State.TimeUntilLookAtRetarget -= DeltaTime;
    if (State.TimeUntilLookAtRetarget <= 0.f)
    {
        FVector MoveDir(FMath::FRandRange(-1.f, 1.f), FMath::FRandRange(-1.f, 1.f), 0.f);
        MoveDir = MoveDir.GetSafeNormal2D();
        if (MoveDir.IsNearlyZero())
        {
            MoveDir = FVector(1.f, 0.f, 0.f);
        }
        State.EpisodeLookAtVelocity = MoveDir * DroneConfig->LookAtMoveSpeedCmSec;
        State.TimeUntilLookAtRetarget = FMath::Max(DroneConfig->LookAtRetargetIntervalSec, 0.25f);
    }

    State.EpisodeLookAtTarget += State.EpisodeLookAtVelocity * DeltaTime;
    State.EpisodeLookAtTarget.Z = State.Drone->GetActorLocation().Z;

    State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
    State.Drone->SetCommanderTargetLocation(State.EpisodeTarget);
}

void ADroneTrainingManager::StoreAgentAction(int32 AgentId, const TArray<float>& Action)
{
    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId)
        {
            State.CurrentAction = Action;
            break;
        }
    }
}

void ADroneTrainingManager::SavePolicyToAsset()
{
	// Abort saving if the trainer explicitly failed (e.g. background python heavily crashed)
	if (PPOTrainer && PPOTrainer->HasTrainingFailed())
	{
	    UE_LOG(LogTemp, Error, TEXT("DroneTrainingManager: Training has failed! Aborting save to prevent corruption."));
	    return;
	}

	const FString SaveDir = ActiveCheckpointDirectory.IsEmpty() ? ResolveCheckpointDirectory() : ActiveCheckpointDirectory;
	const FString PolicySnapshotPath = SaveDir / TEXT("PolicyNet.onnx");
	const FString CriticSnapshotPath = SaveDir / TEXT("CriticNet.onnx");
	IFileManager::Get().MakeDirectory(*SaveDir, /*bTree=*/true);

	const ADronePawn* SampleDrone = (ActiveDrones.Num() > 0) ? ActiveDrones[0].Drone : nullptr;
	const FDroneCheckpointMetadata Meta = DroneLearningPolicyInit::BuildExpectedMetadata(
		DroneConfig, SampleDrone, GetPhaseDisplayName(CurrentTrainingPhase));
	DroneLearningPolicyInit::WriteCheckpointMetadata(SaveDir, Meta);

	// --- Step 1a: SNAPSHOT SAVE (PRIMARY — guaranteed binary write to filesystem) ---
	if (Policy)
	{
		if (ULearningAgentsNeuralNetwork* LivePolicyNet = Policy->GetPolicyNetworkAsset())
		{
			FFilePath FP; FP.FilePath = PolicySnapshotPath;
			LivePolicyNet->SaveNetworkToSnapshot(FP);
			UE_LOG(LogTemp, Warning, TEXT("DroneTrainingManager: Policy snapshot written to: %s"), *PolicySnapshotPath);
		}
		if (ULearningAgentsNeuralNetwork* LiveEncoderNet = Policy->GetEncoderNetworkAsset())
		{
			const FString EncoderSnapshotPath = SaveDir / TEXT("EncoderNet.onnx");
			FFilePath FP; FP.FilePath = EncoderSnapshotPath;
			LiveEncoderNet->SaveNetworkToSnapshot(FP);
			UE_LOG(LogTemp, Warning, TEXT("DroneTrainingManager: Encoder snapshot written to: %s"), *EncoderSnapshotPath);
		}
		if (ULearningAgentsNeuralNetwork* LiveDecoderNet = Policy->GetDecoderNetworkAsset())
		{
			const FString DecoderSnapshotPath = SaveDir / TEXT("DecoderNet.onnx");
			FFilePath FP; FP.FilePath = DecoderSnapshotPath;
			LiveDecoderNet->SaveNetworkToSnapshot(FP);
			UE_LOG(LogTemp, Warning, TEXT("DroneTrainingManager: Decoder snapshot written to: %s"), *DecoderSnapshotPath);
		}
	}

	if (Critic)
	{
		if (ULearningAgentsNeuralNetwork* LiveCriticNet = Critic->GetCriticNetworkAsset())
		{
			FFilePath FP; FP.FilePath = CriticSnapshotPath;
			LiveCriticNet->SaveNetworkToSnapshot(FP);
			UE_LOG(LogTemp, Warning, TEXT("DroneTrainingManager: Critic snapshot written to: %s"), *CriticSnapshotPath);
		}
	}

	// --- Step 1b: ASSET SAVE (SECONDARY — syncs Content Browser UAsset for editor) ---
	if (Policy && NeuralNetAsset)
	{
		if (ULearningAgentsNeuralNetwork* LivePolicyNet = Policy->GetPolicyNetworkAsset())
		{
			LivePolicyNet->SaveNetworkToAsset(NeuralNetAsset);
		}
		NeuralNetAsset->ForceMarkDirty();
		UE_LOG(LogTemp, Log, TEXT("DroneTrainingManager: Policy weights copied to persistent asset."));
	}

	if (Critic && CriticNeuralNetAsset)
	{
		if (ULearningAgentsNeuralNetwork* LiveCriticNet = Critic->GetCriticNetworkAsset())
		{
			LiveCriticNet->SaveNetworkToAsset(CriticNeuralNetAsset);
		}
		CriticNeuralNetAsset->ForceMarkDirty();
		UE_LOG(LogTemp, Log, TEXT("DroneTrainingManager: Critic weights copied to persistent asset."));
	}

	// --- Step 2: FLUSH ASSET TO DISK ---
	// ForceMarkDirty() only marks the UObject dirty in RAM. Without this explicit flush,
	// stopping PIE discards the dirty package and the .uasset on disk keeps old weights.
#if WITH_EDITOR
	{
		TArray<UPackage*> PackagesToSave;
		if (NeuralNetAsset)
		{
			if (UPackage* Pkg = NeuralNetAsset->GetPackage())
				PackagesToSave.Add(Pkg);
		}
		if (CriticNeuralNetAsset)
		{
			if (UPackage* Pkg2 = CriticNeuralNetAsset->GetPackage())
				PackagesToSave.Add(Pkg2);
		}

		if (PackagesToSave.Num() > 0)
        {
            // FIX 2: Check the return value. If the file is read-only (source control lock,
            // Windows ACL, Perforce exclusive checkout), SavePackages returns false and the
            // old un-trained weights stay on disk — log a hard ERROR so it can't be missed.
            const bool bSavedOK = UEditorLoadingAndSavingUtils::SavePackages(PackagesToSave, /*bOnlyDirty=*/false);
            if (bSavedOK)
            {
                UE_LOG(LogTemp, Warning, TEXT("DroneTrainingManager: Neural Network .uasset files written to DISK [OK]."));
            }
            else
            {
                UE_LOG(LogTemp, Error, TEXT("DroneTrainingManager: CRITICAL — SavePackages FAILED! "
                    "The .uasset may be read-only or locked. Snapshot (PolicyNet.onnx) is still safe, "
                    "but the .uasset on disk still holds OLD weights. Check file permissions!"));
                if (GEngine) GEngine->AddOnScreenDebugMessage(-1, 15.f, FColor::Red,
                    TEXT("SAVE FAILED: .uasset write blocked! Snapshot safe but .uasset holds old weights. Check file permissions."));
            }
        }
	}
#endif

	if (GEngine)
	{
	    GEngine->AddOnScreenDebugMessage(-1, 8.0f, FColor::Green,
	        TEXT("SAVED TO DISK: Neural Networks are safe. You may stop PIE now."));
	}
}


void ADroneTrainingManager::GracefullyStopTraining()
{
    if (!bIsTraining) return;

    // 1. Disable the training loop FIRST so no new RunTraining() call can fire between
    //    the save and the PIE stop. This also stops the Python subprocess from receiving
    //    new heartbeats, causing it to flush and park its optimization state cleanly.
    bIsTraining = false;
    
    // Clear the auto-save timer so we don't redundantly save the frozen net during shutdown
    GetWorldTimerManager().ClearTimer(SaveTimerHandle);

    // 2. Extract final sandbox weights into the permanent asset AND flush to disk.
    //    SavePolicyToAsset() now calls UEditorLoadingAndSavingUtils::SavePackages() internally,
    //    so Ctrl+Shift+S / Save All is NO LONGER required after this call.
    SavePolicyToAsset();

    UE_LOG(LogTemp, Warning, TEXT("[DroneTraining] GracefullyStopTraining complete: bIsTraining=false, weights saved to disk. Safe to stop PIE."));
}

// =============================================================================
// Phase 5 Helper: FindValidNavWaypoints
// =============================================================================
TArray<FVector> ADroneTrainingManager::FindValidNavWaypoints(const FVector& StartLoc)
{
    if (!DroneConfig) return {};
    UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
    if (!NavSys) return {};

    const float MinHover   = DroneConfig->NavMinHoverHeight;
    const float MaxHover   = DroneConfig->NavMaxHoverHeight;
    const float RayLen     = DroneConfig->FloorFindRayLength;
    const float ValRadius  = DroneConfig->SpawnValidationRadius;
    const float SearchRad  = DroneConfig->NavDestinationRadius;

    // Query params for all geometry traces in this function
    FCollisionObjectQueryParams GeomParams;
    GeomParams.AddObjectTypesToQuery(ECC_WorldStatic);
    GeomParams.AddObjectTypesToQuery(ECC_WorldDynamic);
    FCollisionQueryParams TraceParams;
    TraceParams.TraceTag = FName("Phase5NavFloor");
    FCollisionShape SphereShape = FCollisionShape::MakeSphere(ValRadius);

    // --- Step 1: Project start onto NavMesh (large Z tolerance handles elevated platforms) ---
    FNavLocation ProjectedStart;
    FVector NavStart = StartLoc;
    if (NavSys->ProjectPointToNavigation(StartLoc, ProjectedStart, FVector(600.f, 600.f, 2000.f)))
    {
        NavStart = ProjectedStart.Location;
    }

    // --- Step 2: Sample random reachable destination with enough horizontal distance ---
    // Accept PARTIAL paths so the drone can navigate between disconnected NavMesh islands
    // (e.g. elevated cube roof and ground floor).
    FNavLocation DestNavLoc;
    bool bFoundDest = false;
    for (int32 Attempt = 0; Attempt < 15; ++Attempt)
    {
        if (NavSys->GetRandomReachablePointInRadius(NavStart, SearchRad, DestNavLoc))
        {
            // Require minimum horizontal travel so the path has at least one turn
            if (FVector::Dist2D(NavStart, DestNavLoc.Location) > 600.f)
            {
                bFoundDest = true;
                break;
            }
        }
    }
    if (!bFoundDest)
    {
        UE_LOG(LogTemp, Warning, TEXT("[Phase5] FindValidNavWaypoints: could not find reachable destination from (%.0f, %.0f, %.0f)"),
            StartLoc.X, StartLoc.Y, StartLoc.Z);
        return {};
    }

    // --- Step 3: Find path. Accept partial paths (cross-island travel). ---
    UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(
        GetWorld(), NavStart, DestNavLoc.Location);
    if (!Path || Path->PathPoints.Num() < 2)
    {
        return {};
    }
    // Note: we deliberately do NOT reject Path->IsPartial() here.
    // A partial path means the NavMesh could not route fully on the 2D graph
    // (two disconnected islands), but the points are still geometrically valid.
    // The drone will fly in a straight line over the gap, which is exactly the
    // intended behaviour for elevated-platform-to-floor transitions.

    TArray<FVector> PathPoints = Path->PathPoints;
    
    // POST-PROCESS BISECTOR PUSHING (Wider Corners)
    if (PathPoints.Num() >= 3)
    {
        for (int32 i = 1; i < PathPoints.Num() - 1; ++i)
        {
            FVector Prev = PathPoints[i - 1];
            FVector Curr = PathPoints[i];
            FVector Next = PathPoints[i + 1];

            FVector Prev2D(Prev.X, Prev.Y, 0.f);
            FVector Curr2D(Curr.X, Curr.Y, 0.f);
            FVector Next2D(Next.X, Next.Y, 0.f);

            FVector DirIn = (Curr2D - Prev2D).GetSafeNormal();
            FVector DirOut = (Next2D - Curr2D).GetSafeNormal();
            
            if (FVector::DotProduct(DirIn, DirOut) < 0.98f)
            {
                FVector Bisector = (DirIn - DirOut).GetSafeNormal();
                FVector OffsetPoint = Curr + Bisector * 150.f;

                FNavLocation ProjectedOffset;
                if (NavSys->ProjectPointToNavigation(OffsetPoint, ProjectedOffset, FVector(200.f, 200.f, 500.f)))
                {
                    PathPoints[i] = ProjectedOffset.Location;
                }
            }
        }
    }

    // --- Step 4: Elevate each waypoint above its local floor ---
    TArray<FVector> Result;
    Result.Reserve(PathPoints.Num());

    for (const FVector& RawPt : PathPoints)
    {
        // Cast downward from slightly above the NavMesh surface to find the actual floor mesh.
        FHitResult FloorHit;
        const FVector TraceDown = RawPt - FVector(0.f, 0.f, RayLen);
        const bool bFloorHit = GetWorld()->LineTraceSingleByObjectType(
            FloorHit,
            RawPt + FVector(0.f, 0.f, 50.f),  // start just above nav surface
            TraceDown,
            GeomParams, TraceParams);

        // Use the actual mesh surface Z; fall back to NavMesh Z if nothing was hit.
        const float FloorZ  = bFloorHit ? FloorHit.ImpactPoint.Z : RawPt.Z;
        const float HoverZ  = FloorZ + FMath::RandRange(MinHover, MaxHover);
        const FVector ElevPt(RawPt.X, RawPt.Y, HoverZ);

        // Reject points that are inside blocking geometry after elevation
        // (e.g. the hover height pushed us into a low ceiling).
        const bool bInsideMesh = GetWorld()->OverlapAnyTestByObjectType(
            ElevPt, FQuat::Identity, GeomParams, SphereShape, TraceParams);
        if (bInsideMesh)
        {
            // Try the minimum hover instead — sometimes that fits under a ceiling.
            const FVector MinPt(RawPt.X, RawPt.Y, FloorZ + MinHover);
            if (!GetWorld()->OverlapAnyTestByObjectType(
                    MinPt, FQuat::Identity, GeomParams, SphereShape, TraceParams))
            {
                Result.Add(MinPt);
            }
            // else: skip this waypoint entirely
            continue;
        }
        Result.Add(ElevPt);
    }

    return (Result.Num() >= 2) ? Result : TArray<FVector>{};
}

// =============================================================================
// Phase 5 Helper: FindValidSpawnLocation
// =============================================================================
FVector ADroneTrainingManager::FindValidSpawnLocation(const FVector& CellCenter)
{
    if (!DroneConfig) return CellCenter;
    UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());

    const float MinHover  = DroneConfig->NavMinHoverHeight;
    const float MaxHover  = DroneConfig->NavMaxHoverHeight;
    const float RayLen    = DroneConfig->FloorFindRayLength;
    const float ValRadius = DroneConfig->SpawnValidationRadius;

    FCollisionObjectQueryParams GeomParams;
    GeomParams.AddObjectTypesToQuery(ECC_WorldStatic);
    FCollisionQueryParams TraceParams;
    FCollisionShape SphereShape = FCollisionShape::MakeSphere(ValRadius);

    // Project the XY cell center onto the NavMesh to get a valid surface point
    FNavLocation NavLoc;
    FVector Candidate = CellCenter;  // default: use caller-provided height

    if (NavSys && NavSys->ProjectPointToNavigation(
            CellCenter, NavLoc, FVector(800.f, 800.f, 2000.f)))
    {
        // Cast downward from the NavMesh surface to find the actual floor mesh
        FHitResult FloorHit;
        const bool bHit = GetWorld()->LineTraceSingleByObjectType(
            FloorHit,
            NavLoc.Location + FVector(0.f, 0.f, 50.f),
            NavLoc.Location - FVector(0.f, 0.f, RayLen),
            GeomParams, TraceParams);

        const float FloorZ = bHit ? FloorHit.ImpactPoint.Z : NavLoc.Location.Z;
        Candidate = FVector(CellCenter.X, CellCenter.Y,
                            FloorZ + FMath::RandRange(MinHover, MaxHover));
    }

    // Final overlap check: reject spawn if it's inside a wall or mesh
    if (GetWorld()->OverlapAnyTestByObjectType(
            Candidate, FQuat::Identity, GeomParams, SphereShape, TraceParams))
    {
        // Fallback to the original grid height — better than spawning inside a wall
        UE_LOG(LogTemp, Warning,
            TEXT("[Phase5] FindValidSpawnLocation: overlap at candidate (%.0f,%.0f,%.0f) — using fallback height."),
            Candidate.X, Candidate.Y, Candidate.Z);
        return CellCenter;
    }
    return Candidate;
}

FVector ADroneTrainingManager::CalculatePurePursuitTarget(const TArray<FVector>& Points, const FVector& PawnLocation, float LookAheadDistance, float CornerLookAheadScalar, float* OutCrossTrackErrorSq)
{
    if (Points.Num() == 0) return PawnLocation;
    if (Points.Num() == 1) return Points[0];

    float ClosestSq = UE_BIG_NUMBER;
    int32 ClosestSegment = 0;
    FVector ClosestPoint = Points[0];

    // 1. Find the closest point on the path segments
    for (int32 i = 0; i < Points.Num() - 1; ++i)
    {
        const FVector& A = Points[i];
        const FVector& B = Points[i + 1];
        
        // Manual point-on-segment projection
        FVector Segment = B - A;
        float SegmentLengthSq = Segment.SizeSquared();
        FVector Pt;
        if (SegmentLengthSq < KINDA_SMALL_NUMBER)
        {
            Pt = A;
        }
        else
        {
            float t = FMath::Clamp(FVector::DotProduct(PawnLocation - A, Segment) / SegmentLengthSq, 0.0f, 1.0f);
            Pt = A + t * Segment;
        }

        float DistSq = FVector::DistSquared(PawnLocation, Pt);
        if (DistSq < ClosestSq)
        {
            ClosestSq = DistSq;
            ClosestSegment = i;
            ClosestPoint = Pt;
        }
    }

    if (OutCrossTrackErrorSq)
    {
        *OutCrossTrackErrorSq = ClosestSq;
    }

    float RemainingDist = LookAheadDistance;
    FVector CurrentPt = ClosestPoint;
    
    for (int32 i = ClosestSegment; i < Points.Num() - 1; ++i)
    {
        const FVector& SegmentEnd = Points[i + 1];
        float DistToEnd = FVector::Dist(CurrentPt, SegmentEnd);

        if (RemainingDist <= DistToEnd)
        {
            // The pure pursuit target falls exactly within this segment
            FVector Dir = (SegmentEnd - CurrentPt).GetSafeNormal();
            return CurrentPt + Dir * RemainingDist;
        }
        else
        {
            // Need to round the corner to the next segment
            RemainingDist -= DistToEnd;
            CurrentPt = SegmentEnd;
        }
    }

    // If we run out of path string, clamp to the very last point
    return Points.Last();
}

void ADroneTrainingManager::ComputeReward(float RLDeltaTime)
{
    if (!DroneConfig) return;
    const FRewardWeights& W = DroneConfig->RewardWeights;

    // CRITICAL FIX: The Python subprocess blocks the Game Thread during sync (freezing).
    // This creates massive DeltaTime spikes (e.g. 2.0s). In PPO, multiplying a single step's reward
    // by 2.0s creates a massive reward anomaly that permanently destroys the gradient!
    // We strictly clamp the DeltaTime analyzed by the neural network to prevent hitch-corruption.
    float SafeDeltaTime = FMath::Min(RLDeltaTime, RLStepInterval * 2.0f);

    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (!State.Drone) continue;
        
        FVector droneLoc = State.Drone->GetActorLocation();
        
        // CRITICAL PROTECTION: Physics Glitches generating NaNs will corrupt the entire Neural Net gradient pool!
        if (droneLoc.ContainsNaN() || State.Drone->GetVelocity().ContainsNaN())
        {
            State.LastStepReward = 0.0f; // Clear old step reward so we don't recycle it
            continue; // Skip this tick entirely to protect the training data
        }
        
        const FVector activeTarget = State.EpisodeTarget;

        FVector toTarget = (activeTarget - droneLoc).GetSafeNormal();
        float targetDist = FVector::Dist(droneLoc, activeTarget);

        if (State.PreviousDistanceToTarget < 0.f)
        {
            State.PreviousDistanceToTarget = targetDist;
        }

        // 1. Target Progress Reward (Classic Continuous Physics)
        float deltaDist = State.PreviousDistanceToTarget - targetDist;
        float deltaDistPerSec = deltaDist / FMath::Max(SafeDeltaTime, 0.0001f);
        State.LastProgressPerSec = deltaDistPerSec;
        
        // Active speed ceiling for progress normalization (matches vReward / jackpot scaling).
        float VelActiveCeiling = DroneConfig ? DroneConfig->MaxAllowedSpeed : 1000.f;
        if (State.EpisodeSpeedLimit > 1.f)
        {
            VelActiveCeiling = State.EpisodeSpeedLimit;
        }
        const float ProgressSpeedNorm = FMath::Max(VelActiveCeiling, 100.f);

        // SHARPENED DISTANCE PENALTY: Phase 2+ farming fix
        // Uses a non-linear scaling to make being "just outside" more expensive than being "far away"
        // in terms of relative trade-offs with facing/stability rewards.
        const float SuccessRadiusForPenalty = DroneConfig
            ? FMath::Max(DroneConfig->JackpotSuccessRadiusCm, 50.f)
            : 200.f;

        float distNormalized = FMath::Clamp(targetDist / DroneConfig->LostDistance, 0.f, 1.f);
        float distPenalty = -distNormalized;
        if (targetDist > SuccessRadiusForPenalty)
        {
            // Significantly increase penalty as they linger outside the success zone
            // to counteract the lure of 'free' facing/stability points.
            const float LingerPenalty = FMath::Pow(distNormalized, 0.7f) * 1.5f;
            const bool bClosingFast = deltaDistPerSec >= DroneConfig->DistPenaltyProgressReliefSpeedCmSec;
            distPenalty -= LingerPenalty * (bClosingFast ? DroneConfig->DistPenaltyScaleWhenProgressing : 1.f);
        }

        const float SignedZErrEarly = activeTarget.Z - droneLoc.Z;
        const float AbsZErrEarly = FMath::Abs(SignedZErrEarly);
        if (IsPhase2Training(CurrentTrainingPhase) && DroneConfig
            && SignedZErrEarly > DroneConfig->Phase2BelowTargetDistPenaltyMinZErrCm
            && AbsZErrEarly <= DroneConfig->Phase2BelowTargetDistPenaltyMaxZErrCm
            && targetDist > 200.f)
        {
            distPenalty *= DroneConfig->Phase2BelowTargetDistPenaltyScale;
        }
        
        float targetReward = FMath::Clamp((deltaDistPerSec / ProgressSpeedNorm) + distPenalty, -5.f, 2.f);

        State.PreviousDistanceToTarget = targetDist;
        
        // TakeoffArmor: ramps jitter/drift penalties only (tilt magnitude/rate are not armored).
        const float TakeoffArmorDuration = FMath::Max(DroneConfig->TakeoffArmorDurationSec, 0.1f);
        float TakeoffArmor = FMath::Clamp(State.TimeSinceReset / TakeoffArmorDuration, 0.05f, 1.0f);
        FRotator rot = State.Drone->GetActorRotation();
        float absPitch = FMath::Abs(FMath::UnwindDegrees(rot.Pitch));
        float absRoll = FMath::Abs(FMath::UnwindDegrees(rot.Roll));
        float MaxTilt = FMath::Max(absPitch, absRoll);

        const float MaxTiltCap = FMath::Max(DroneConfig->MaxAllowedTiltDeg, 1.f);
        const float TiltComfort = FMath::Clamp(DroneConfig->TiltComfortDeg, 0.f, MaxTiltCap);
        float tiltExcessPenalty = 0.f;
        if (MaxTilt > MaxTiltCap)
        {
            const float TiltExcess = (MaxTilt - MaxTiltCap) / MaxTiltCap;
            tiltExcessPenalty = FMath::Square(TiltExcess);
        }
        State.LastTiltExcessPenalty = tiltExcessPenalty;

        // Mild stability below comfort band (discourages unnecessary bank without blocking cruise).
        float stability = 0.f;
        if (MaxTilt > TiltComfort)
        {
            stability = -FMath::Clamp(FMath::Pow((MaxTilt - TiltComfort) / FMath::Max(MaxTiltCap - TiltComfort, 1.f), 2.f), 0.f, 1.f);
        }

        // Direct orientation jitter penalty: suppress rapid roll/pitch oscillations (wobble) without forbidding banking.
        const float CurrentSinPitch = FMath::Sin(FMath::DegreesToRadians(rot.Pitch));
        const float CurrentSinRoll = FMath::Sin(FMath::DegreesToRadians(rot.Roll));
        float orientationJitterPenalty = 0.f;
        if (!State.bRecentlyReset)
        {
            const float PitchDelta = FMath::Abs(CurrentSinPitch - State.PreviousSinPitch);
            const float RollDelta = FMath::Abs(CurrentSinRoll - State.PreviousSinRoll);
            const float OrientationJitter = FMath::Clamp(PitchDelta + RollDelta, 0.f, 2.f);
            orientationJitterPenalty = OrientationJitter * TakeoffArmor;
            State.LastOrientationJitter = orientationJitterPenalty;
        }
        else
        {
            State.LastOrientationJitter = 0.f;
        }
        State.PreviousSinPitch = CurrentSinPitch;
        State.PreviousSinRoll = CurrentSinRoll;

        // --- HEADING DRIFT PENALTY (yaw changes per step) ---
        // Applied when no explicit look-at heading is being used (e.g., Phase 1).
        float headingDriftPenalty = 0.f;
        const bool bHasExplicitLookAt = State.bUseEpisodeLookAt;

        if (!State.bRecentlyReset && !bHasExplicitLookAt)
        {
            // Shortest-path delta to avoid 1° vs 359° wrap issues.
            const float yawDeltaDeg = FMath::Abs(FMath::FindDeltaAngleDegrees(rot.Yaw, State.PreviousYawDeg));
            constexpr float FullPenaltyAtDegPerStep = 15.f;
            const float yawDeltaNorm = FMath::Clamp(yawDeltaDeg / FullPenaltyAtDegPerStep, 0.f, 1.f);
            headingDriftPenalty = yawDeltaNorm * TakeoffArmor;
        }
        State.LastHeadingDriftPenalty = headingDriftPenalty;
        State.PreviousYawDeg = rot.Yaw;
        
        // 3. 3D Kinematic Velocity Alignment (Directional Alignment Scalar)
        // Use the active speed ceiling as the normalization ref so the NN is rewarded
        // for being fast *relative to the current limit*, not the max global speed.
        
        float CurrentSpeed = State.Drone->GetVelocity().Size();
        FVector VelocityNormalized = State.Drone->GetVelocity().GetSafeNormal();
        
        // Phase 1 (no episode speed limit): flat cruise — no approach brake profile or overspeed shaping.
        const bool bApplyApproachSpeedProfile =
            (CurrentTrainingPhase != EDroneTrainingPhase::Phase1_PositionOnly)
            || (State.EpisodeSpeedLimit > 1.f);

        const float JackpotSpeedThreshold = FMath::Min(
            DroneConfig->JackpotSpeedThresholdMaxCm,
            VelActiveCeiling * DroneConfig->JackpotSpeedLimitFraction);

        float DesiredSpeed = VelActiveCeiling;
        if (bApplyApproachSpeedProfile)
        {
            const float SuccessRadius = DroneConfig
                ? FMath::Max(DroneConfig->JackpotSuccessRadiusCm, 50.f)
                : 200.f;
            const float BrakingStart = FMath::Max(
                GetBrakingStartDistanceCm(DroneConfig, CurrentTrainingPhase, VelActiveCeiling),
                SuccessRadius + 50.f);
            const float ApproachBlend = FMath::Clamp(
                (targetDist - SuccessRadius) / FMath::Max(BrakingStart - SuccessRadius, 1.f),
                0.f,
                1.f);
            const float MinApproachFraction = FMath::Clamp(DroneConfig->MinApproachDesiredSpeedFraction, 0.05f, 0.5f);
            DesiredSpeed = VelActiveCeiling * FMath::Max(ApproachBlend, MinApproachFraction);
            if (targetDist <= SuccessRadius)
            {
                DesiredSpeed = FMath::Min(DesiredSpeed, JackpotSpeedThreshold);
            }
        }
        const float DesiredSpeedRef = FMath::Max(DesiredSpeed, 1.f);

        const float SpeedNormRef = bApplyApproachSpeedProfile ? DesiredSpeedRef : FMath::Max(VelActiveCeiling, 1.f);
        float SpeedFactor = FMath::Clamp(CurrentSpeed / SpeedNormRef, 0.f, 1.f);
        if (bApplyApproachSpeedProfile && DesiredSpeedRef > 1.f)
        {
            const float GraceMult = 1.f + FMath::Max(DroneConfig->OverspeedGraceFraction, 0.f);
            const float SpeedCeilingForVReward = DesiredSpeedRef * GraceMult;
            if (CurrentSpeed > SpeedCeilingForVReward)
            {
                const float RefFloor = FMath::Max(
                    DesiredSpeedRef,
                    VelActiveCeiling * FMath::Clamp(DroneConfig->OverspeedReferenceMinFraction, 0.05f, 0.5f),
                    JackpotSpeedThreshold);
                const float OvershootRatio = FMath::Clamp(
                    (CurrentSpeed - SpeedCeilingForVReward) / RefFloor,
                    0.f,
                    FMath::Max(DroneConfig->OverspeedMaxRatio, 0.5f));
                SpeedFactor = FMath::Clamp(1.f - OvershootRatio, 0.f, 1.f);
            }
        }

        float vReward = FVector::DotProduct(VelocityNormalized, toTarget) * SpeedFactor;
        vReward = FMath::Clamp(vReward, -1.f, 1.f);

        float overspeedPenalty = 0.f;
        if (bApplyApproachSpeedProfile)
        {
            const float SuccessRadius = DroneConfig
                ? FMath::Max(DroneConfig->JackpotSuccessRadiusCm, 50.f)
                : 200.f;
            const float NearSuccessScale = FMath::Max(DroneConfig->OverspeedDisableNearSuccessRadiusScale, 1.f);
            const bool bSuppressOverspeedNearGoal = targetDist <= (SuccessRadius * NearSuccessScale);

            if (!bSuppressOverspeedNearGoal)
            {
                const float GraceMult = 1.f + FMath::Max(DroneConfig->OverspeedGraceFraction, 0.f);
                const float SpeedCeiling = DesiredSpeedRef * GraceMult;
                if (CurrentSpeed > SpeedCeiling)
                {
                    const float RefFloor = FMath::Max(
                        DesiredSpeedRef,
                        VelActiveCeiling * FMath::Clamp(DroneConfig->OverspeedReferenceMinFraction, 0.05f, 0.5f),
                        JackpotSpeedThreshold);
                    const float RawRatio = (CurrentSpeed - SpeedCeiling) / RefFloor;
                    const float OverspeedRatio = FMath::Clamp(
                        RawRatio,
                        0.f,
                        FMath::Max(DroneConfig->OverspeedMaxRatio, 0.5f));
                    overspeedPenalty = FMath::Square(OverspeedRatio);
                }
            }
        }
        State.LastOverspeedPenalty = overspeedPenalty;

        // --- SPEED DEMAND & KINEMATIC FREEDOM ---
        // SpeedDemandPhase forces the drone to go fast when far from target.
        // KinematicFreedom grants permission to tilt and use effort without penalty, active either
        // when far from target (accelerating) OR moving fast near target (braking).
        const float FadeRadius = GetSpeedUtilizationFadeRadiusCm(DroneConfig, CurrentTrainingPhase);
        const bool bSpeedLimitActive = (State.EpisodeSpeedLimit > 1.f);
        float SpeedDemandPhase = bSpeedLimitActive
            ? FMath::Clamp((targetDist - 200.f) / FMath::Max(FadeRadius - 200.f, 1.f), 0.f, 1.f)
            : 0.f;

        if (bSpeedLimitActive && IsPhase2Training(CurrentTrainingPhase) && DroneConfig
            && DroneConfig->Phase2SpeedDemandMaxZErrCm > 0.f)
        {
            const float XYDistForDemand = FVector::Dist2D(droneLoc, activeTarget);
            const float AbsZForDemand = FMath::Abs(activeTarget.Z - droneLoc.Z);
            if (AbsZForDemand > DroneConfig->Phase2SpeedDemandMaxZErrCm && XYDistForDemand < DroneConfig->ZProgressMaxXYCm)
            {
                const float ZSpan = FMath::Max(DroneConfig->Phase2BelowTargetDistPenaltyMaxZErrCm - DroneConfig->Phase2SpeedDemandMaxZErrCm, 1.f);
                const float ZOver = AbsZForDemand - DroneConfig->Phase2SpeedDemandMaxZErrCm;
                const float ZAtten = FMath::Clamp(1.f - (ZOver / ZSpan), 0.12f, 1.f);
                SpeedDemandPhase *= ZAtten;
            }
        }
        
        // SpeedFactor tracks if the drone is physically moving fast relative to its ceiling.
        const float SpeedFactorForFreedom = FMath::Clamp(CurrentSpeed / FMath::Max(VelActiveCeiling * 0.5f, 100.f), 0.f, 1.f);
        const float KinematicFreedom = FMath::Max(SpeedDemandPhase, SpeedFactorForFreedom);

        // Forward alignment: how directly velocity is pointed at the target (0 if sideways/backward)
        const float ForwardAlignment = FMath::Max(0.f, FVector::DotProduct(VelocityNormalized, toTarget));

        // --- SPEED TRACKING REWARD & DEFICIT (transit / profile) ---
        float speedTrackingReward = 0.f;
        float speedDeficitPenalty = 0.f;
        if (bSpeedLimitActive && SpeedDemandPhase > 0.f && DesiredSpeed > 1.f)
        {
            const float TrackingError = FMath::Clamp(FMath::Abs(CurrentSpeed - DesiredSpeed) / DesiredSpeedRef, 0.f, 1.f);
            speedTrackingReward = (1.f - TrackingError) * ForwardAlignment * SpeedDemandPhase;
            const float SpeedDeficit = FMath::Clamp(1.f - (CurrentSpeed / DesiredSpeedRef), 0.f, 1.f);
            speedDeficitPenalty = SpeedDeficit * ForwardAlignment * SpeedDemandPhase;
        }
        State.LastSpeedTrackingReward = speedTrackingReward;

        // 4. Angular velocity penalties — roll/pitch vs yaw separated (Tier 2).
        // angVelPenalty uses X/Y only so we do not double-count yaw with YawAngularVelocityPenaltyFactor.
        float angVelPenalty = 0.f;
        float yawSpinPenalty = 0.f;
        if (UPrimitiveComponent* PhysBody = State.Drone->GetPhysicsBody())
        {
            const FVector angVelDeg = PhysBody->GetPhysicsAngularVelocityInDegrees();
            const float rollPitchSpinMag = FVector(angVelDeg.X, angVelDeg.Y, 0.f).Size();
            const float yawSpeed = FMath::Abs(angVelDeg.Z);
            State.LastYawRateDegPerSec = yawSpeed;

            const float RollPitchRefDegPerSec = FMath::Max(DroneConfig->MaxRollPitchRateDegPerSec * 2.5f, 120.f);
            const float rollPitchNorm = FMath::Clamp(rollPitchSpinMag / RollPitchRefDegPerSec, 0.f, 1.f);
            angVelPenalty = FMath::Square(rollPitchNorm);

            // Ignore moderate |ωz| so heading corrections are not taxed like "spin farming".
            static constexpr float YawSpinDeadbandDegPerSec = 45.f;
            static constexpr float YawPenaltyRefDegPerSec   = 160.f;
            const float yawAboveDeadband = FMath::Max(0.f, yawSpeed - YawSpinDeadbandDegPerSec);
            const float yawSpan = FMath::Max(YawPenaltyRefDegPerSec - YawSpinDeadbandDegPerSec, 1.f);
            const float yawNorm = FMath::Clamp(yawAboveDeadband / yawSpan, 0.f, 1.f);
            //yawSpinPenalty = FMath::Square(yawNorm) * TakeoffArmor;
        }

        // --- LOOK-AT / FACING REWARD ---
        float YawErrorDeg = 0.f;
        const FVector DesiredLookDir = ResolveDesiredLookDir2D(State.Drone, State, &YawErrorDeg);

        // Horizontal forward (pawn projection to XY) vs desired XY heading — matches observation local heading objective.
        const FVector FacingForwardXY = DroneHeadingObjective::GetActorForwardDirectionXY(State.Drone);
        float facingReward = FMath::Clamp(FVector::DotProduct(FacingForwardXY, DesiredLookDir), -1.f, 1.f);

        // Scale positive facing by tilt (use StabilityMultiplierRefDeg — not the 35° excess cap).
        const float StabilityRefDeg = FMath::Max(DroneConfig->StabilityMultiplierRefDeg, 1.f);
        float StabilityMultiplier = 1.0f - FMath::Clamp(MaxTilt / StabilityRefDeg, 0.f, 1.f);
        const float FaceTumbleMultiplier = FMath::Max(1.0f - angVelPenalty, 0.f);

        // BUG FIX: Only scale positive facingReward (see prior note on wrong-way + spin exploit).
        if (facingReward > 0.f)
        {
            facingReward *= (FaceTumbleMultiplier * StabilityMultiplier);
        }

        float lookAtTrackingReward = 0.f;
        if (CurrentTrainingPhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking && State.bUseEpisodeLookAt)
        {
            const float YawWindow = FMath::Max(DroneConfig->LookAtTrackingYawWindowDeg, 5.f);
            const float AbsYawErr = FMath::Abs(YawErrorDeg);
            if (AbsYawErr <= YawWindow)
            {
                const float AlignScore = 1.f - (AbsYawErr / YawWindow);
                lookAtTrackingReward = DroneConfig->LookAtTrackingRewardFactor * AlignScore
                    * (FaceTumbleMultiplier * StabilityMultiplier);
            }
            else
            {
                const float Misalign = FMath::Clamp((AbsYawErr - YawWindow) / 90.f, 0.f, 1.f);
                lookAtTrackingReward = -DroneConfig->LookAtMisalignPenaltyFactor * Misalign;
            }
        }

        // STABLE STRAFING: Allowed to move independently of facing.
        // We removed the severe multiplying penalty to velocity/target metrics that occurred when not facing perfectly,
        // which previously caused the drone to completely halt progression until yaw was fully aligned.
        // Both Progression and Facing rewards are fully additive and unencumbered here.
        
        // Speed points are only awarded if it's not completely sideways tumbling out of the sky.
        if (vReward > 0.f)
        {
            vReward *= StabilityMultiplier;
        }

        // Phase-aware hover zone radius (used for hoverStabilizationReward).
        float HoverZoneRadius = 200.f;

        // HOVER STABILIZATION: reward dampening physics when inside the target zone.
        // Zone is wider in early phases so the agent gets jackpot experience more often
        // and can learn what "at the target" feels like before the curriculum tightens it.

        float hoverStabilizationReward = 0.f;
        const bool bProgressIsNonWorsening = (deltaDistPerSec >= -10.f);
        if (targetDist <= HoverZoneRadius)
        {
             // Reward lowering speed close to 0
             float HoverSpeedScore = 1.0f - FMath::Clamp(CurrentSpeed / FMath::Max(JackpotSpeedThreshold, 1.f), 0.f, 1.f);
             // Reward lowering angular spin close to 0
             float HoverSpinScore = 1.0f - FMath::Clamp(angVelPenalty * 2.0f, 0.f, 1.f);
             
             // Integral Distance Reward logic: Scale reward based on accumulated time inside boundaries
             float IntegralHoverBonus = State.TimeInTargetRadius * 1.5f;

             hoverStabilizationReward = (HoverSpeedScore + HoverSpinScore + IntegralHoverBonus) * 1.5f; 
        }

        // --- TARGET CENTERING (bullseye): full bonus at/inside inner radius, smooth falloff to outer edge ---
        float targetCenteringReward = 0.f;
        const float OuterR = FMath::Max(DroneConfig->TargetCenteringOuterRadiusCm, 10.f);
        float InnerR = FMath::Clamp(DroneConfig->TargetCenteringInnerRadiusCm, 5.f, OuterR - 5.f);
        if (targetDist <= OuterR)
        {
            float RingScalar = 1.f;
            if (targetDist > InnerR)
            {
                const float Span = FMath::Max(OuterR - InnerR, 1.f);
                const float t = FMath::Clamp((targetDist - InnerR) / Span, 0.f, 1.f);
                RingScalar = 1.f - t * t * (3.f - 2.f * t);
            }
            targetCenteringReward = RingScalar * W.TargetCenteringFactor;
        }

        // --- APPROACH-PHASE YAW INCENTIVE ---
        if (targetDist > 200.f)
        {
            static constexpr float ApproachYawWindow = 45.f;
            if (YawErrorDeg < ApproachYawWindow)
            {
                float alignFactor = 1.f - (YawErrorDeg / ApproachYawWindow);
                float proximityScale = 1.f - FMath::Clamp(targetDist / DroneConfig->LostDistance, 0.f, 1.f);
                hoverStabilizationReward += alignFactor * proximityScale * 0.5f;
            }
        }

        // --- ALTITUDE PROGRESS (3D reach — reduces |Z error|) ---
        const float SignedZErr = activeTarget.Z - droneLoc.Z;
        const float AbsZErr = FMath::Abs(SignedZErr);
        State.LastAbsZErrorCm = AbsZErr;
        State.LastXYDistToTargetCm = FVector::Dist2D(droneLoc, activeTarget);
        State.Last3DDistToTargetCm = targetDist;

        if (State.PreviousAbsZErrorCm < 0.f)
        {
            State.PreviousAbsZErrorCm = AbsZErr;
        }
        const float ZImproveCm = State.PreviousAbsZErrorCm - AbsZErr;
        const float ZProgressRef = FMath::Max(DroneConfig->AltitudeProgressRefCm, 10.f);
        float AltitudeFactor = W.AltitudeProgressFactor;
        float ClimbFactor = W.ClimbHintFactor;
        if (IsPhase2Training(CurrentTrainingPhase) && DroneConfig)
        {
            AltitudeFactor *= DroneConfig->Phase2AltitudeProgressMultiplier;
            ClimbFactor *= DroneConfig->Phase2ClimbHintMultiplier;
        }

        float altitudeProgressReward = AltitudeFactor
            * FMath::Clamp(ZImproveCm / ZProgressRef, -1.f, 1.f);
        if (SignedZErr > DroneConfig->ClimbHintMinAltitudeErrorCm)
        {
            altitudeProgressReward += ClimbFactor
                * FMath::Clamp(State.Drone->GetVelocity().Z / 400.f, 0.f, 1.f);
        }
        bool bHasDetachedThruster = false;
        {
            TArray<UThrusterComponent*> Thrusters;
            State.Drone->GetComponents<UThrusterComponent>(Thrusters);
            for (UThrusterComponent* Thr : Thrusters)
            {
                if (Thr && Thr->IsDetached())
                {
                    bHasDetachedThruster = true;
                    break;
                }
            }
        }
        if (bHasDetachedThruster)
        {
            altitudeProgressReward *= DroneConfig->DetachedAltitudeBoost;
        }
        State.PreviousAbsZErrorCm = AbsZErr;
        State.LastAltitudeProgressReward = altitudeProgressReward;

        // --- STAY-ALOFT BONUS ---
        const float StayAloftXYRange = FMath::Max(DroneConfig->StayAloftXYRangeCm, 100.f);
        float XYDist = State.LastXYDistToTargetCm;
        float StayAloftXYScale = FMath::Clamp(1.f - (XYDist / StayAloftXYRange), 0.f, 1.f);
        float AltitudeDiff = AbsZErr;
        const float StayAloftAltMax = FMath::Max(GetStayAloftMaxAltitudeDiffCm(DroneConfig, CurrentTrainingPhase), 50.f);
        float stayAloftBonus = (AltitudeDiff <= StayAloftAltMax) ? (0.2f * StayAloftXYScale) : 0.0f;

        // --- JITTER PENALTY ---
        // Suppressed during bRecentlyReset (first ~1s after spawn) to avoid the cold-start spike:
        // a warm loaded policy immediately outputs non-zero throttles against a zeroed PreviousAction
        // buffer, making the first RL step look like a violent thruster slam even though no physical
        // action change occurred. Suppressing here lets PreviousAction stabilize to real values first.
        float jitterPenalty = 0.f;
        if (!State.bRecentlyReset && State.PreviousAction.Num() > 0 && State.CurrentAction.Num() > 0)
        {
            const int32 ThrottleChannels = FMath::Min(4, FMath::Min(State.CurrentAction.Num(), State.PreviousAction.Num()));
            for (int32 actionIdx = 0; actionIdx < ThrottleChannels; actionIdx++)
            {
                const float diff = FMath::Abs(State.CurrentAction[actionIdx] - State.PreviousAction[actionIdx]);
                // Penalize throttle chattering directly; this targets wobble without over-penalizing gimbal steering.
                jitterPenalty += diff;
            }
            if (ThrottleChannels > 0)
            {
                jitterPenalty /= ThrottleChannels;
                jitterPenalty *= 2.0f;
            }
        }
        const float actionDelta = jitterPenalty;
        State.PreviousAction = State.CurrentAction;

        float effortPenalty = 0.f;
        const TArray<float>& EffortSource = (State.AppliedActuatorAction.Num() >= 4) ? State.AppliedActuatorAction : State.CurrentAction;
        if (EffortSource.Num() > 0)
        {
            float ThrusterSum = 0.f;
            int32 ThrusterCount = 0;
            for (int32 ActionIdx = 0; ActionIdx < EffortSource.Num() && ActionIdx < 4; ++ActionIdx)
            {
                ThrusterSum += FMath::Clamp(EffortSource[ActionIdx], 0.f, 1.f);
                ThrusterCount++;
            }
            if (ThrusterCount > 0)
            {
                const float AvgThrust = ThrusterSum / ThrusterCount;
                const float EffortAttenuation = 1.f - (KinematicFreedom * 0.85f);
                effortPenalty = FMath::Square(AvgThrust) * EffortAttenuation;
            }
        }

        float tiltRatePenalty = 0.f;
        if (UPrimitiveComponent* PhysBody = State.Drone->GetPhysicsBody())
        {
            const FVector LocalAngVel = PhysBody->GetComponentTransform().InverseTransformVectorNoScale(PhysBody->GetPhysicsAngularVelocityInDegrees());
            const float RollPitchRate = FMath::Sqrt(FMath::Square(LocalAngVel.X) + FMath::Square(LocalAngVel.Y));
            const float MaxRate = FMath::Max(DroneConfig->MaxRollPitchRateDegPerSec, 1.f);
            const float RateExcess = FMath::Max(0.f, RollPitchRate - MaxRate) / MaxRate;
            tiltRatePenalty = FMath::Square(RateExcess);
            const float TiltFreedomAtten = FMath::Clamp(DroneConfig->KinematicFreedomTiltAttenuation, 0.f, 1.f);
            tiltRatePenalty *= (1.f - (KinematicFreedom * TiltFreedomAtten * 0.80f));
        }

        // Detached-thruster recovery reward: only active when at least one thruster is detached AND recovery is physically feasible.
        float detachedRecoveryReward = 0.f;
        if (State.bHoverFeasibleAfterFailure && State.Drone->MovementComp)
        {
            bool bHasDetached = false;
            for (int32 SlotIdx = 0; SlotIdx < DroneSchemaConstants::NumThrusterSlots; ++SlotIdx)
            {
                if (!State.Drone->MovementComp->IsSlotOperational(SlotIdx))
                {
                    bHasDetached = true;
                    break;
                }
            }

            if (bHasDetached)
            {
                const float SpeedScore = 1.f - FMath::Clamp(CurrentSpeed / 300.f, 0.f, 1.f);
                const float TiltScore = 1.f - FMath::Clamp(MaxTilt / FMath::Max(DroneConfig->MaxAllowedTiltDeg, 1.f), 0.f, 1.f);
                const float SpinScore = 1.f - FMath::Clamp(angVelPenalty * 2.0f, 0.f, 1.f);
                detachedRecoveryReward = (0.35f * SpeedScore + 0.45f * TiltScore + 0.20f * SpinScore) * TakeoffArmor;
            }
        }

        float sensorPenalty = 0.f;
        bool bIsScraping = false;
        float DownSensorDensityForEscape = 1.f; // defaults to "floor is solid" until sensor reads otherwise
        float WorstCaseSensorDensity = 0.f;     // Cache for anti-farming check
        
        // Phase 5 corridor training uses a higher obstacle penalty to enforce tight wall avoidance.
        // Phases 1-4 use the base ObstaclePenaltyFactor from the config.
        const float PenaltyScale = (CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor && DroneConfig)
            ? DroneConfig->Phase5ObstaclePenaltyFactor
            : (DroneConfig ? DroneConfig->RewardWeights.ObstaclePenaltyFactor : 1.0f);

        UDroneSensorComponent* SensorComp = State.Drone->FindComponentByClass<UDroneSensorComponent>();
        if (SensorComp)
        {
            TArray<float> Readings;
            SensorComp->GetProximityReadings(Readings);
            WorstCaseSensorDensity = (Readings.Num() > 16) ? Readings[16] : 0.f;
            const TArray<FVector>& SensorDirs = SensorComp->GetDirections();

            // Local-space velocity for the directional component.
            // Tells the NN *which action* to change, not just that it's wrong.
            FVector DroneLocalVelNorm = State.Drone->GetActorTransform()
                .InverseTransformVectorNoScale(State.Drone->GetVelocity())
                .GetSafeNormal();

            // BUG FIX: Only iterate the 12 *directional* rays (SensorDirs.Num()).
            // Readings has 13 entries: slots 0-11 = directional rays, slot 12 = aggregate
            // WorstCaseDensity. The aggregate is already the max of slots 0-11, so including
            // it in the penalty loop double-counts the worst obstacle, adding up to
            // -21 * PenaltyScale of phantom penalty per frame. Excluding it corrects this.
            const int32 DirectionalCount = FMath::Min(Readings.Num() - 1, SensorDirs.Num());

            float sensorRelief = 0.f;

            for (int32 si = 0; si < DirectionalCount; si++)
            {
                const float density = Readings[si];

                // --- Floor Proximity Forgiveness (Weighted Penalties) ---
                // If the ray is pointing largely downwards in World Space, heavily scale down its penalty 
                // so the drone is allowed to safely fly at low altitudes without triggering a massive echo-chamber penalty.
                // Conversely, if pointing forward, penalize heavily.
                FVector WorldRayDir = State.Drone->GetActorRotation().RotateVector(SensorDirs[si]);
                float RayPenaltyScale = PenaltyScale;
                if (WorldRayDir.Z < -0.2f)
                {
                    RayPenaltyScale *= 0.1f; // Massively reduced from 0.4f to allow floor skimming
                }
                else if (WorldRayDir.Z > 0.5f)
                {
                    RayPenaltyScale *= 0.5f; // Mitigate ceiling scraping to prevent instant paralysis
                }
                
                if (WorldRayDir.X > 0.5f)
                {
                    RayPenaltyScale *= 2.0f; // Much harsher penalty for approaching forward walls
                }

                // --- Soft ramp: fires from density 0.3 (~370 cm at 1000 cm range) ----------
                // Provides >200 cm of continuous gradient for the NN to react to before contact.
                if (density > 0.3f)
                {
                    // Linear 0→1 as density goes 0.3→1.0
                    float SoftFactor = (density - 0.3f) / 0.7f;
                    sensorPenalty -= RayPenaltyScale * 3.0f * SoftFactor;
                }

                // --- Hard exponential spike: density > 0.7 (~168 cm) -----------------------
                // True normalized exponential: curve = (e^(k*x) - 1) / (e^k - 1), k=4
                // At density=0.7 → curve=0, at density=1.0 → curve=1.
                // Max magnitude: -15 * PenaltyScale per ray at contact.
                if (density > 0.7f)
                {
                    static constexpr float kExpK   = 4.0f;
                    static constexpr float kExpNorm = 53.598f; // e^4 - 1, pre-computed
                    float HardFactor = (density - 0.7f) / 0.3f;           // 0→1 as density 0.7→1.0
                    float ExpCurve   = (FMath::Exp(kExpK * HardFactor) - 1.0f) / kExpNorm; // 0→1
                    sensorPenalty -= RayPenaltyScale * 15.0f * ExpCurve;
                }

                // --- Scraping flag: density > 0.9 (~68 cm) ----------------------------------
                if (density > 0.9f)
                {
                    bIsScraping = true;
                }

                // --- Directional velocity penalty -------------------------------------------
                // If the drone is actively flying TOWARDS a hot sensor, add extra penalty
                // proportional to both proximity and closing velocity.
                if (density > 0.3f)
                {
                    float VelTowardSensor = FVector::DotProduct(DroneLocalVelNorm, SensorDirs[si]);
                    if (VelTowardSensor > 0.f)
                    {
                        sensorPenalty -= RayPenaltyScale * density * VelTowardSensor * 3.0f;
                    }
                    else if (VelTowardSensor < -0.1f)
                    {
                        // Provide an active relief gradient for backing away!
                        // Bypasses the soft cap below so the Neural Network gets an uncompressed reward for taking escape action
                        sensorRelief += RayPenaltyScale * density * FMath::Abs(VelTowardSensor) * 4.0f;
                    }
                }
            }

            // BUG FIX: Soft-compress the total sensor penalty!
            // A hard Max() cap (or hitting the global reward clamp) creates a completely flat reward surface. 
            // In a flat surface, the PPO gradient collapses to zero. The drone learns to "play dead" 
            // (output zero throttle) because thrusting incurs a jitter penalty without improving the capped sensor penalty.
            // This rational curve preserves a continuous, non-zero gradient no matter how deep the drone is stuck.
            const float SoftCapThreshold = -15.0f * PenaltyScale;
            if (sensorPenalty < SoftCapThreshold)
            {
                float Overshoot = SoftCapThreshold - sensorPenalty; // positive magnitude
                float MaxExtraPenalty = 5.0f * PenaltyScale; 
                // Asymptotes at (SoftCapThreshold - MaxExtraPenalty) = -20.0f * PenaltyScale
                sensorPenalty = SoftCapThreshold - (MaxExtraPenalty * (Overshoot / (Overshoot + (10.0f * PenaltyScale))));
            }

            // Apply uncompressed relief! Overcomes jitter penalty and encourages escape
            sensorPenalty += sensorRelief;

            // Cache down-sensor density for the escape bonus below.
            // Slot 5 in DroneSensorComponent is the Down (-Z) ray.
            DownSensorDensityForEscape = (Readings.Num() > 5) ? Readings[5] : 1.0f;
        }

        if (bIsScraping)
        {
            // By NOT clamping targetReward, vReward, and facingReward to 15%, 
            // the NN retains a strong incentive to reach the target, which mathematically
            // justifies the thrust/jitter penalties necessary to escape the obstacle.

            // CRITICAL RECOVERY OVERRIDE: Stop the drone from giving up!
            // When scraped against an obstacle, the jitter penalty heavily suppresses thruster activation.
            // By wiping the jitter penalty, the neural net is free to wildly explore escape actions.
            jitterPenalty = 0.f;

            // Immediately reward the direct INTENT to thrust while stuck!
            // This guarantees an instant positive gradient for fighting back, circumventing 
            // the initial velocity=0 dilemma where `sensorRelief` hasn't kicked in yet.
            float ThrusterSum = 0.f;
            const TArray<float>& ScrapeSource = (State.AppliedActuatorAction.Num() >= 4) ? State.AppliedActuatorAction : State.CurrentAction;
            const int32 NumMotors = FMath::Min(4, ScrapeSource.Num());
            for (int32 mIdx = 0; mIdx < NumMotors; ++mIdx) { ThrusterSum += FMath::Clamp(ScrapeSource[mIdx], 0.f, 1.f); }
            float AvgThrust = ThrusterSum / FMath::Max(1, NumMotors);
            
            // Generate a massive localized bonus (+3.0 per tick at full throttle) to break the freeze.
            sensorPenalty += AvgThrust * 3.0f * PenaltyScale;

            // BUG FIX: Do NOT force stability = -1.0f here.
            // Give a small "lift is possible" escape bonus when the floor is clear.
            // Down-ray slot (index 5): density < 0.5 means the drone can safely thrust up.
            if (DownSensorDensityForEscape < 0.5f)
            {
                sensorPenalty += 0.5f; // tiny upward escape signal
            }
        }

        // We allow the drone to freely dive below its initial spawn grid to reach generated 3D targets!
        // The dynamic raytraced sensorPenalty fully handles floor scraping logic now.

        // Curriculum Fading based on Config Blend Parameter
        float DynamicDistWeight = FMath::Lerp(W.DistanceToTargetFactor * 1.5f, W.DistanceToTargetFactor, DroneConfig->CurriculumBlend);
        float DynamicFaceWeight = FMath::Lerp(W.FacingTargetFactor * 0.1f, W.FacingTargetFactor, DroneConfig->CurriculumBlend);
        float DynamicVelWeight = FMath::Lerp(W.VelocityAlignmentFactor * 0.5f, W.VelocityAlignmentFactor, DroneConfig->CurriculumBlend);

        // HOVER SURVIVAL REWARD:
        // A small positive constant reward for maintaining altitude successfully.
        // It's intentionally larger than the *downward proximity penalty* so that
        // high sensor density near the floor doesn't cause a negative feedback loop that makes it give up.
        // ANTI-FARMING: Only pay out when near obstacles (WorstCaseDensity > 0.5) so it doesn't farm empty air!
        float hoverSurvivalReward = 0.f;
        const bool bHasRelevantSensorContact = WorstCaseSensorDensity > 0.25f;
        const float targetProximity = 1.f - FMath::Clamp(targetDist / FMath::Max(DroneConfig->LostDistance, 1.f), 0.f, 1.f);
        if (droneLoc.Z > 30.f && MaxTilt < 80.f && bHasRelevantSensorContact && bProgressIsNonWorsening)
        {
            hoverSurvivalReward = 0.35f * PenaltyScale * targetProximity;
        }

        // Outside the target zone, keep hover-style rewards low so progress dominates.
        if (targetDist > HoverZoneRadius)
        {
            hoverStabilizationReward *= 0.25f;
            stayAloftBonus *= 0.4f;
        }

        // Jitter only: KinematicFreedom does not attenuate tilt magnitude/rate penalties.
        orientationJitterPenalty *= (1.f - (KinematicFreedom * 0.70f));
        const float TiltFreedomAttenStability = FMath::Clamp(DroneConfig->KinematicFreedomTiltAttenuation, 0.f, 1.f);
        stability *= (1.f - (KinematicFreedom * TiltFreedomAttenStability * 0.80f));

        float r = (targetReward * DynamicDistWeight) +
                  (vReward * DynamicVelWeight) + 
                  (stability * W.StabilityFactor) + 
                  (tiltExcessPenalty * W.TiltExcessPenaltyFactor) +
                  (facingReward * DynamicFaceWeight) + 
                  (jitterPenalty * W.JitterPenaltyFactor) + 
                  (orientationJitterPenalty * W.OrientationJitterPenaltyFactor) +
                  (headingDriftPenalty * W.HeadingDriftPenaltyFactor) +
                  (effortPenalty * W.EffortPenaltyFactor) +
                  (tiltRatePenalty * W.TiltRatePenaltyFactor) +
                  (detachedRecoveryReward * W.DetachedRecoveryRewardFactor) +
                  (overspeedPenalty * W.OverspeedSoftPenaltyFactor) +
                  (speedTrackingReward * W.SpeedTrackingRewardFactor) +
                  (angVelPenalty * W.AngularVelocityPenaltyFactor) +
                  (yawSpinPenalty * W.YawAngularVelocityPenaltyFactor) +
                  //sensorPenalty +  reemoving sensor penalty 
                  (speedDeficitPenalty * W.SpeedDeficitPenaltyFactor) +
                  altitudeProgressReward +
                  hoverStabilizationReward + 
                  stayAloftBonus + 
                  hoverSurvivalReward + 
                  targetCenteringReward +
                  lookAtTrackingReward;
                  // Note: Time efficiency is a one-shot bonus at the jackpot moment (PendingReward),
                  // not a per-step penalty. See the jackpot block above.
                  
        const float PerStepClamp = FMath::Max(DroneConfig->MaxPerStepRewardMagnitude, 1.f);
        r = FMath::Clamp(r, -PerStepClamp, PerStepClamp);
                  
        // Correctly accumulate continuous physics rewards by DeltaTime
        // and pull any instantaneous state terminal discrete punishments cleanly into PPO memory map
        State.LastStepReward = (r * SafeDeltaTime) + State.PendingReward;
        
        // Final sanity check before passing to the framework memory map
        if (!FMath::IsFinite(State.LastStepReward))
        {
             State.LastStepReward = 0.f;
        }

        State.LastTargetTerm = (targetReward * DynamicDistWeight) * SafeDeltaTime;
        State.LastHoverTerm = (hoverStabilizationReward + hoverSurvivalReward + stayAloftBonus + targetCenteringReward) * SafeDeltaTime;
        State.LastSpinTerm = ((angVelPenalty * W.AngularVelocityPenaltyFactor) + (yawSpinPenalty * W.YawAngularVelocityPenaltyFactor)
            + (tiltRatePenalty * W.TiltRatePenaltyFactor) + (tiltExcessPenalty * W.TiltExcessPenaltyFactor)) * SafeDeltaTime;
        State.LastSensorTerm = sensorPenalty * SafeDeltaTime;
        State.LastTiltDeg = MaxTilt;
        State.LastYawErrorDeg = YawErrorDeg;
        State.LastActionEffort = effortPenalty;
        State.LastActionDelta = actionDelta;
        State.LastRecoverySignal = bIsScraping ? 1.f : 0.f;
        State.LastSpeedDeficitPenalty = speedDeficitPenalty;
        State.LastLookAtTrackingTerm = lookAtTrackingReward * SafeDeltaTime;

        if (bLogRewardComponents && State.AgentId == 0) // Log Agent 0 only to avoid console flood
        {
            /*
             UE_LOG(LogTemp, Log, TEXT("Agent 0 | Target: %.2f | Vel: %.2f | Face: %.2f | Jitter: %.2f | Sensor: %.2f | HoverInt: %.2f | Total: %.3f"),
                (targetReward * DynamicDistWeight) * SafeDeltaTime,
                (vReward * DynamicVelWeight) * SafeDeltaTime,
                (facingReward * DynamicFaceWeight) * SafeDeltaTime,
                (jitterPenalty * W.JitterPenaltyFactor) * SafeDeltaTime,
                sensorPenalty * SafeDeltaTime,
                hoverStabilizationReward * SafeDeltaTime,
                State.LastStepReward);
                */
             
             DrawDebugString(GetWorld(), droneLoc + FVector(0, 0, 150),
                FString::Printf(TEXT("Rwd: %.2f | Snsr: %.2f%s"),
                    State.LastStepReward, sensorPenalty,
                    bIsScraping ? TEXT(" [SCRAPING]") : TEXT("")),
                nullptr, bIsScraping ? FColor::Red : FColor::White, SafeDeltaTime);
        }
        
        // Track physics vector for neural network latency modeling
        if (UPrimitiveComponent* PC = State.Drone->GetPhysicsBody())
        {
             State.PreviousVelocity = PC->GetPhysicsLinearVelocity();
        }

        State.EpisodeReward += State.LastStepReward;
        State.PendingReward = 0.f; // Wipe back down to zero to prevent snowballing
    }
}

void ADroneTrainingManager::StoreAgentActionTelemetry(
    int32 AgentId,
    const TArray<float>& RawActions,
    const TArray<float>& LogicalCommands,
    const TArray<float>& AppliedActuators,
    int32 NonFiniteCount,
    int32 ClampedCount)
{
    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId)
        {
            State.RawPolicyAction = RawActions;
            State.CurrentAction = LogicalCommands;
            State.AppliedActuatorAction = AppliedActuators;
            State.LastNonFiniteActCount = NonFiniteCount;
            State.LastClampedActCount = ClampedCount;
            break;
        }
    }
}

void ADroneTrainingManager::StoreAgentObservationTelemetry(
    int32 AgentId,
    const TArray<float>& Observation,
    int32 NonFiniteCount,
    int32 ClampedCount)
{
    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId)
        {
            State.LatestObservation = Observation;
            State.LastNonFiniteObsCount = NonFiniteCount;
            State.LastClampedObsCount = ClampedCount;
            break;
        }
    }
}

bool ADroneTrainingManager::UseHoverTrimResidualActionsForControl() const
{
    return DroneConfig ? DroneConfig->bUseHoverTrimResidualActions : true;
}

float ADroneTrainingManager::GetResidualThrottleHalfRangeForControl() const
{
    return DroneConfig ? DroneConfig->ResidualThrottleHalfRange : 0.55f;
}

const FDroneTrainingState* ADroneTrainingManager::FindTrainingStateForDrone(const ADronePawn* Drone) const
{
    if (!Drone)
    {
        return nullptr;
    }
    for (const FDroneTrainingState& State : ActiveDrones)
    {
        if (State.Drone == Drone)
        {
            return &State;
        }
    }
    return nullptr;
}

float ADroneTrainingManager::GetRollingMeanEpisodeReward() const
{
    if (RollingEpisodeRewards.IsEmpty())
    {
        return 0.f;
    }
    double Sum = 0.0;
    for (float V : RollingEpisodeRewards)
    {
        Sum += V;
    }
    return static_cast<float>(Sum / static_cast<double>(RollingEpisodeRewards.Num()));
}

float ADroneTrainingManager::GetRollingSuccessRate() const
{
    if (RollingEpisodeSuccesses.IsEmpty())
    {
        return 0.f;
    }
    int32 Hits = 0;
    for (uint8 S : RollingEpisodeSuccesses)
    {
        Hits += S ? 1 : 0;
    }
    return static_cast<float>(Hits) / static_cast<float>(RollingEpisodeSuccesses.Num());
}

FString ADroneTrainingManager::ResolveCheckpointDirectory() const
{
    const FName ProfileId = DroneConfig ? DroneConfig->PhysicsProfile.ProfileId : FName(TEXT("ArcDrone_StandardQuad_v1"));
    return DroneLearningPolicyInit::GetVersionedSnapshotDirectory(ProfileId, UseHoverTrimResidualActionsForControl());
}

FString ADroneTrainingManager::GetPhaseDisplayName(EDroneTrainingPhase Phase) const
{
    switch (Phase)
    {
    case EDroneTrainingPhase::Phase1_PositionOnly:         return TEXT("Phase 1: Position Only");
    case EDroneTrainingPhase::Phase2_FixedYaw:             return TEXT("Phase 2: Fixed Yaw");
    case EDroneTrainingPhase::Phase3_FullDecoupling:       return TEXT("Phase 3: Full Decoupling");
    case EDroneTrainingPhase::Phase4_MovingLookAtTracking: return TEXT("Phase 4: Moving Look-At Tracking");
    case EDroneTrainingPhase::Phase5_ContinuousPatrol:     return TEXT("Phase 5: Continuous Patrol");
    case EDroneTrainingPhase::Phase6_NavMeshCorridor:      return TEXT("Phase 6: NavMesh Corridor");
    default:                                               return TEXT("Unknown");
    }
}

void ADroneTrainingManager::LogEffectiveStartupConfiguration(const ADronePawn* SampleDrone) const
{
    const FString PhaseName = GetPhaseDisplayName(CurrentTrainingPhase);
    const bool bUseResidual = UseHoverTrimResidualActionsForControl();
    const float Wind = DroneConfig ? DroneConfig->WindStrength : 0.f;
    const float Gust = DroneConfig ? DroneConfig->WindGustInterval : 0.f;
    const float FailChance = DroneConfig ? DroneConfig->ThrusterFailureChancePerSecond : 0.f;
    const float StartDetach = DroneConfig ? DroneConfig->StartWithDetachedThrusterChance : 0.f;
    const bool bAllowP1Detach = DroneConfig ? DroneConfig->bAllowStartDetachInPhase1 : false;
    const float ImpactChance = DroneConfig ? DroneConfig->ImpactPunchChancePerSecond : 0.f;
    const float MaxSpeed = DroneConfig ? DroneConfig->MaxAllowedSpeed : 2000.f;
    const float MinSpeed = DroneConfig ? DroneConfig->MinTrainingSpeedLimit : 0.f;
    const float EnvelopeR = DroneConfig ? DroneConfig->GetEffectiveEnvelopeRadiusCm() : 200.f;

    UE_LOG(LogTemp, Warning, TEXT("========== DRONE TRAINING EFFECTIVE CONFIG =========="));
    UE_LOG(LogTemp, Warning, TEXT("  Phase           : %s"), *PhaseName);
    UE_LOG(LogTemp, Warning, TEXT("  Mode            : %s"),
        bRunDeterministicActuatorCalibration ? TEXT("CALIBRATION (Step A Deterministic)") :
        (bIsTraining ? TEXT("TRAINING (PPO + Python)") : TEXT("INFERENCE (policy frozen)")));
    UE_LOG(LogTemp, Warning, TEXT("  Schema          : Obs=v%d(%d floats) | Act=v%d(%d floats, %s)"),
        DroneSchemaConstants::ObservationSchemaVersion, DroneSchemaConstants::ObservationDim,
        DroneSchemaConstants::ActionSchemaVersion, DroneSchemaConstants::NumActions,
        *DroneSchemaConstants::GetActionContractName(bUseResidual));
    UE_LOG(LogTemp, Warning, TEXT("  CheckpointDir   : %s | Status=%s"), *ActiveCheckpointDirectory, *CheckpointStatusMessage);
    UE_LOG(LogTemp, Warning, TEXT("  Disturbances    : Wind=%.1f (Gust=%.1fs) | Fail/s=%.3f | StartDetach=%.2f (P1Allow=%s) | Impact/s=%.3f"),
        Wind, Gust, FailChance, StartDetach, bAllowP1Detach ? TEXT("true") : TEXT("false"), ImpactChance);
    UE_LOG(LogTemp, Warning, TEXT("  Targets & Speed : TargetR=[%.0f..%.0f]cm | SpeedLimit=[%.0f..%.0f]cm/s | EnvelopeR=%.0fcm"),
        MinTargetRadius, MaxTargetRadius, MinSpeed, MaxSpeed, EnvelopeR);

    if (SampleDrone)
    {
        const UPrimitiveComponent* PhysBody = SampleDrone->GetPhysicsBody();
        const FVector COM = PhysBody ? PhysBody->GetCenterOfMass() : FVector::ZeroVector;
        UE_LOG(LogTemp, Warning, TEXT("  PhysicsBody     : Profile=%s | HullMass=%.2fkg | ConnectedAssemblies=%.2fkg | CoupledTotal=%.2fkg | COM=(%.1f,%.1f,%.1f)"),
            *SampleDrone->PhysicsProfile.ProfileId.ToString(),
            SampleDrone->GetHullMassKg(),
            SampleDrone->GetConnectedAssembliesMassKg(),
            SampleDrone->GetTotalCoupledSystemMassKg(),
            COM.X, COM.Y, COM.Z);

        if (SampleDrone->MovementComp)
        {
            bool bHoverFeasible = false;
            const float HoverTrim = SampleDrone->MovementComp->ComputeHoverTrimThrottle(&bHoverFeasible);
            UE_LOG(LogTemp, Warning, TEXT("  ThrusterLayout  : Valid4Slot=%s | HoverTrim=%.3f (Feasible=%s) | Slots=%s"),
                SampleDrone->MovementComp->HasValidFourSlotLayout() ? TEXT("YES") : TEXT("NO"),
                HoverTrim,
                bHoverFeasible ? TEXT("YES") : TEXT("NO"),
                *SampleDrone->MovementComp->GetThrusterOrderSignature());
        }
    }

    if (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly &&
        (Wind > 0.f || FailChance > 0.f || StartDetach > 0.f || ImpactChance > 0.f))
    {
        UE_LOG(LogTemp, Error,
            TEXT("[BaselineGuard] Phase 1 has non-zero disturbances configured in DroneConfig (bEnforceCalmPhase1Baseline=%s). Keep disturbances 0 for baseline hover/position calibration."),
            (DroneConfig && DroneConfig->bEnforceCalmPhase1Baseline) ? TEXT("TRUE (suppressed)") : TEXT("FALSE (ACTIVE!)"));
    }
    UE_LOG(LogTemp, Warning, TEXT("====================================================="));
}

void ADroneTrainingManager::UpdateDisturbanceRecoveryMetrics(FDroneTrainingState& State, float DeltaTime)
{
    if (!State.bDisturbanceActive || !State.Drone || !DroneConfig)
    {
        return;
    }

    UPrimitiveComponent* PhysBody = State.Drone->GetPhysicsBody();
    if (!PhysBody)
    {
        return;
    }

    const FRotator Rot = PhysBody->GetComponentRotation();
    const float AbsTilt = FMath::Max(FMath::Abs(FMath::UnwindDegrees(Rot.Pitch)), FMath::Abs(FMath::UnwindDegrees(Rot.Roll)));
    const float AngRateMag = PhysBody->GetPhysicsAngularVelocityInDegrees().Size();
    const float Speed = PhysBody->GetPhysicsLinearVelocity().Size();

    const bool bInStableEnvelope =
        AbsTilt <= (DroneConfig->MaxAllowedTiltDeg * 0.5f)
        && AngRateMag <= DroneConfig->MaxRollPitchRateDegPerSec
        && Speed <= 300.f;

    static constexpr float RequiredRecoveryHoldSec = 1.0f;
    if (bInStableEnvelope)
    {
        State.TimeInStableRecoveryEnvelopeSec += DeltaTime;
        if (!State.bRecoveredFromDisturbance && State.TimeInStableRecoveryEnvelopeSec >= RequiredRecoveryHoldSec)
        {
            State.bRecoveredFromDisturbance = true;
            State.RecoveryDurationSec = FMath::Max(0.f, State.TimeInEpisode - State.DisturbanceTimestampSec);
            UE_LOG(LogTemp, Log, TEXT("[Recovery] Agent %d recovered from %s in %.2fs"),
                State.AgentId, *State.ActiveDisturbanceType.ToString(), State.RecoveryDurationSec);
        }
    }
    else if (!State.bRecoveredFromDisturbance)
    {
        State.TimeInStableRecoveryEnvelopeSec = 0.f;
    }
}

void ADroneTrainingManager::StepDeterministicActuatorCalibration(float DeltaTime)
{
    CalibrationElapsedSec += DeltaTime;
    const int32 Stage = FMath::FloorToInt(CalibrationElapsedSec / 2.0f) % 12;

    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (!State.Drone || !State.Drone->MovementComp)
        {
            continue;
        }

        TArray<float> Throttles;
        TArray<float> YawGimbals;
        TArray<float> PitchGimbals;
        Throttles.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
        YawGimbals.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
        PitchGimbals.Init(0.f, DroneSchemaConstants::NumThrusterSlots);

        const float HoverTrim = State.Drone->MovementComp->ComputeHoverTrimThrottle();
        if (Stage < 4)
        {
            // Stages 0..3: test each slot individually at 0.35 throttle + zero gimbal.
            Throttles[Stage] = 0.35f;
        }
        else if (Stage == 4)
        {
            // Stage 4: collective calibrated hover trim (expect near-neutral Z hold, zero torque).
            for (int32 i = 0; i < 4; ++i) Throttles[i] = HoverTrim;
        }
        else if (Stage == 5)
        {
            // Stage 5: positive yaw/lateral gimbal symmetry (+1.0 on all slots).
            for (int32 i = 0; i < 4; ++i) { Throttles[i] = HoverTrim; YawGimbals[i] = 1.0f; }
        }
        else if (Stage == 6)
        {
            // Stage 6: negative yaw/lateral gimbal symmetry (-1.0 on all slots).
            for (int32 i = 0; i < 4; ++i) { Throttles[i] = HoverTrim; YawGimbals[i] = -1.0f; }
        }
        else if (Stage == 7)
        {
            // Stage 7: positive pitch gimbal symmetry (+1.0 on all slots).
            for (int32 i = 0; i < 4; ++i) { Throttles[i] = HoverTrim; PitchGimbals[i] = 1.0f; }
        }
        else if (Stage == 8)
        {
            // Stage 8: negative pitch gimbal symmetry (-1.0 on all slots).
            for (int32 i = 0; i < 4; ++i) { Throttles[i] = HoverTrim; PitchGimbals[i] = -1.0f; }
        }
        else if (Stage == 9)
        {
            // Stage 9: hold neutral hover trim.
            for (int32 i = 0; i < 4; ++i) { Throttles[i] = HoverTrim; }
        }
        else
        {
            // Stages 10..11: reset all agents cleanly before repeating.
            if (Stage != LastCalibrationStage)
            {
                ResetAgent(State.AgentId, TEXT("CALIBRATION_CYCLE_RESET"));
            }
            for (int32 i = 0; i < 4; ++i) { Throttles[i] = HoverTrim; }
        }

        State.Drone->MovementComp->SetDesiredThrottles(Throttles);
        State.Drone->MovementComp->SetDesiredGimbalTargets(YawGimbals);
        State.Drone->MovementComp->SetDesiredPitchGimbalTargets(PitchGimbals);
    }

    if (Stage != LastCalibrationStage)
    {
        LastCalibrationStage = Stage;
        if (ActiveDrones.Num() > 0 && ActiveDrones[0].Drone && ActiveDrones[0].Drone->MovementComp)
        {
            const ADronePawn* D = ActiveDrones[0].Drone;
            UPrimitiveComponent* Body = D->GetPhysicsBody();
            const FVector Vel = Body ? Body->GetPhysicsLinearVelocity() : FVector::ZeroVector;
            const FVector Ang = Body ? Body->GetPhysicsAngularVelocityInDegrees() : FVector::ZeroVector;
            UE_LOG(LogTemp, Warning, TEXT("[Calibration Stage %d] Vel=(%.1f,%.1f,%.1f)cm/s AngVel=(%.1f,%.1f,%.1f)deg/s HoverTrim=%.3f"),
                Stage, Vel.X, Vel.Y, Vel.Z, Ang.X, Ang.Y, Ang.Z, D->MovementComp->ComputeHoverTrimThrottle());
        }
    }
}