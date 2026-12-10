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

    /**
     * Total tilt from world vertical in degrees [0..180], from the body up-vector.
     * Unlike max(|Euler pitch|, |Euler roll|) this is free of gimbal-lock artifacts near 90° pitch and
     * correctly measures combined (diagonal) pitch+roll tilt. 0 = level, 90 = on its side, 180 = inverted.
     */
    static float GetTiltFromVerticalDeg(const AActor* Actor)
    {
        if (!Actor)
        {
            return 0.f;
        }
        const float UpZ = FMath::Clamp(Actor->GetActorUpVector().Z, -1.f, 1.f);
        return FMath::RadiansToDegrees(FMath::Acos(UpZ));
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


    static float GetSuccessRadiusCm(const UDroneConfig* Config)
    {
        return Config ? FMath::Max(Config->JackpotSuccessRadiusCm, 50.f) : 200.f;
    }

    /** Active speed ceiling (cm/s): episode speed limit if set, else the global maximum. */
    static float GetActiveSpeedCeilingCmSec(const UDroneConfig* Config, const FDroneTrainingState& State)
    {
        if (State.EpisodeSpeedLimit > 1.f)
        {
            return State.EpisodeSpeedLimit;
        }
        return Config ? Config->MaxAllowedSpeed : 2000.f;
    }

    /** Success-gate speed threshold (cm/s, measured relative to the target). */
    static float GetSuccessSpeedThresholdCmSec(const UDroneConfig* Config, const FDroneTrainingState& State)
    {
        if (!Config)
        {
            return 150.f;
        }
        return FMath::Min(Config->JackpotSpeedThresholdMaxCm,
            GetActiveSpeedCeilingCmSec(Config, State) * Config->JackpotSpeedLimitFraction);
    }

    /** Number of thruster slots that are no longer operational (detached / destroyed). */
    static int32 CountLostThrusters(const ADronePawn* Drone)
    {
        if (!Drone || !Drone->MovementComp)
        {
            return 0;
        }
        int32 Lost = 0;
        for (int32 SlotIdx = 0; SlotIdx < DroneSchemaConstants::NumThrusterSlots; ++SlotIdx)
        {
            Lost += Drone->MovementComp->IsSlotOperational(SlotIdx) ? 0 : 1;
        }
        return Lost;
    }

    static int32 GetMaxThrusterLosses(const UDroneConfig* Config)
    {
        return Config ? FMath::Clamp(Config->MaxThrusterLossesPerEpisode, 0, DroneSchemaConstants::NumThrusterSlots - 1) : 1;
    }

    /** Post-thruster-loss recovery weight: 1 at the loss, linearly 0 at the end of the window, 0 outside it. */
    static float GetThrusterLossRecoveryWeight(const UDroneConfig* Config, const FDroneTrainingState& State)
    {
        const float Window = Config ? Config->ThrusterLossRecoveryWindowSec : 0.f;
        if (Window <= KINDA_SMALL_NUMBER || State.ThrusterLossTimeSec < 0.f)
        {
            return 0.f;
        }
        const float Elapsed = FMath::Max(State.TimeInEpisode - State.ThrusterLossTimeSec, 0.f);
        return FMath::Clamp(1.f - Elapsed / Window, 0.f, 1.f);
    }

    /**
     * Training-only body damage: never lets BodyHealth reach 0, because body "death" detaches every thruster
     * (gameplay destruction behaviour) which is not a recoverable training scenario.
     */
    static void ApplyNonLethalBodyDamage(ADronePawn* Drone, float Damage)
    {
        if (!Drone || Damage <= 0.f)
        {
            return;
        }
        const float Allowed = FMath::Min(Damage, FMath::Max(Drone->BodyHealth - 1.f, 0.f));
        if (Allowed > 0.f)
        {
            Drone->ModifyBodyHealth(-Allowed);
        }
    }

    static FVector RandomHorizontalUnitVector()
    {
        const float Theta = FMath::FRandRange(0.f, 2.f * PI);
        return FVector(FMath::Cos(Theta), FMath::Sin(Theta), 0.f);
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

        const FLearningAgentsPolicySettings PolicySettings = DroneLearningPolicyInit::MakeDronePolicySettings();
        bool bPolicyColdStarted = true;

        if (Policy && Interactor)
        {
            FString PreloadStatus;
            const bool bSnapshotLoaded = DroneLearningPolicyInit::TryPreloadCompatiblePolicyAsset(
                NeuralNetAsset,
                ActiveCheckpointDirectory,
                ExpectedMeta,
                bAllowIncompatibleCheckpointLoad,
                PreloadStatus);

            // Reinitialize unless we have weights that are BOTH from a compatible snapshot (or an explicitly allowed
            // asset warm start) AND shape/hash compatible with the current schema + network settings. Passing an
            // incompatible asset with reinit=false makes SetupPolicy abort, leaving no usable policy.
            const bool bAssetCompatible = DroneLearningPolicyInit::IsPolicyAssetCompatible(NeuralNetAsset, Interactor, PolicySettings);
            const bool bHaveTrustedWeights = bSnapshotLoaded || bWarmStartFromAssetsWithoutSnapshot;
            const bool bShouldReinit = !bAssetCompatible || !bHaveTrustedWeights;
            bPolicyColdStarted = bShouldReinit;

            Policy->SetupPolicy(ManagerRef, InteractorRef, nullptr, NeuralNetAsset, nullptr, true, bShouldReinit, true, PolicySettings);

            if (!bShouldReinit)
            {
                // Encoder/decoder are always re-created above, so their trained weights must come from disk.
                DroneLearningPolicyInit::ApplyDiskSnapshotsToLivePolicy(
                    Policy,
                    ActiveCheckpointDirectory,
                    ExpectedMeta,
                    bAllowIncompatibleCheckpointLoad);
            }
            else
            {
                PreloadStatus += bAssetCompatible
                    ? TEXT(" | COLD START (no compatible snapshot; asset warm start disabled)")
                    : TEXT(" | COLD START (asset empty or incompatible with schema v4 / network settings)");
            }

            CheckpointStatusMessage = PreloadStatus;
            UE_LOG(LogTemp, Warning, TEXT("[CheckpointLoader] Policy: %s"), *CheckpointStatusMessage);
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

                // A cold-started policy always gets a fresh critic (a value function trained for other weights /
                // another schema would only mislead the first PPO iterations).
                const bool bCriticAssetCompatible = DroneLearningPolicyInit::IsCriticAssetCompatible(CriticNeuralNetAsset, Interactor, PolicySettings);
                const bool bHaveTrustedCriticWeights = bCriticSnapshotLoaded || bWarmStartFromAssetsWithoutSnapshot;
                const bool bShouldReinitCritic = bPolicyColdStarted || !bCriticAssetCompatible || !bHaveTrustedCriticWeights;

                Critic->SetupCritic(ManagerRef, InteractorRef, PolicyRef, CriticNeuralNetAsset, bShouldReinitCritic,
                    DroneLearningPolicyInit::MakeDroneCriticSettings(), 1234);

                if (!bShouldReinitCritic)
                {
                    DroneLearningPolicyInit::ApplyDiskSnapshotToLiveCritic(
                        Critic,
                        ActiveCheckpointDirectory,
                        ExpectedMeta,
                        bAllowIncompatibleCheckpointLoad);
                }
                UE_LOG(LogTemp, Warning, TEXT("[CheckpointLoader] Critic: %s%s"), *CriticStatus,
                    bShouldReinitCritic ? TEXT(" | COLD START") : TEXT(""));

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
                        // Training drones are reset, never destroyed: lethal events are reported via ConsumeLethalEvent.
                        NewDrone->SetDeathEnabled(false);
                        if (DroneConfig)
                        {
                            NewDrone->ApplyPhysicsProfileCalibration(DroneConfig->PhysicsProfile);
                            NewDrone->ApplyThrusterDamageModel(DroneConfig->bScaleMaxThrustWithHealth, DroneConfig->MinDegradedThrustFraction);
                            if (NewDrone->MovementComp)
                            {
                                NewDrone->MovementComp->SetMomentBalancedHoverTrimEnabled(DroneConfig->bUseMomentBalancedHoverTrim);
                            }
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

    // Wind direction is shared; whether it applies is decided per agent (episode phase may be a replay phase).
    if (DroneConfig && DroneConfig->WindStrength > 0.f)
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

        // An episode end is already pending for this agent (set on an earlier frame); the trainer will
        // reset it at the next RL step. Re-running the checks on intermediate frames would stack terminal
        // penalties / jackpots multiple times and could overwrite Termination with Truncation (or the reason).
        if (State.CurrentCompletion != ELearningAgentsCompletion::Running)
        {
            State.bTerminatedThisTick = true;
            continue;
        }
        State.bTerminatedThisTick = false;

        const EDroneTrainingPhase EpisodePhase = State.EpisodePhase;
        const bool bDisturbancesActive = AreDisturbancesActiveForPhase(EpisodePhase);
        const float EffectiveWindStrength = (bDisturbancesActive && DroneConfig) ? DroneConfig->WindStrength : 0.f;
        const float EffectiveFailureChance = (bDisturbancesActive && DroneConfig) ? DroneConfig->ThrusterFailureChancePerSecond : 0.f;
        const float EffectiveImpactChance = (bDisturbancesActive && DroneConfig) ? DroneConfig->ImpactPunchChancePerSecond : 0.f;

        State.TimeInEpisode += DeltaTime;
        State.TimeSinceReset += DeltaTime;
        State.TimeSinceLastWaypoint += DeltaTime;
        State.TimeSinceLastPositionJackpot += DeltaTime;

        if (EpisodePhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking)
        {
            UpdatePhase4LookAt(State, DeltaTime);
        }

        if (State.bMovingTargetEpisode || State.bTargetJumpsEnabled)
        {
            UpdateMovingTarget(State, DeltaTime);
        }

        if (EpisodePhase == EDroneTrainingPhase::Phase5_ContinuousPatrol && State.TimeSinceLastWaypoint > 25.0f && !State.bTerminatedThisTick)
        {
            State.bTerminatedThisTick = true;
            State.LastResetReason = "WAYPOINT TIMEOUT (Farming Prevented)";
            State.PendingReward += (DroneConfig ? DroneConfig->RewardWeights.BoundsPenalty : -5.0f);
            if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
            else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
        }

        // --- PHASE 5: NavMesh corridor waypoint advancement (mirrors BTTask_FollowNavPath) ---
        if (EpisodePhase == EDroneTrainingPhase::Phase6_NavMeshCorridor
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
        }

        // --- THRUSTER FAILURE LOGIC (slot-ordered) ---
        if (DroneConfig && EffectiveFailureChance > 0.0f && !State.bRecentlyReset && !State.bTerminatedThisTick)
        {
            if (FMath::FRand() < (EffectiveFailureChance * DeltaTime))
            {
                if (State.Drone && State.Drone->MovementComp)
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

                    // Respect the per-episode thruster-loss budget (default: one).
                    if (CountLostThrusters(State.Drone) < GetMaxThrusterLosses(DroneConfig) && HealthySlots.Num() > 0)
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
                            ApplyNonLethalBodyDamage(State.Drone, BodyDamage);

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

                            float RawDamage = FMath::Clamp(NormalizedDamage, 0.f, 10.f) * HitThruster->MaxHealth;

                            // Loss budget spent: the punch still pushes and damages, but may not detach this thruster.
                            if (CountLostThrusters(State.Drone) >= GetMaxThrusterLosses(DroneConfig))
                            {
                                RawDamage = FMath::Min(RawDamage, FMath::Max(HitThruster->Health - 1.f, 0.f));
                            }

                            // NormalizedAmount = 0 so a clamped RawDamage of 0 really applies no damage
                            // (ApplyNormalizedDamage falls back to NormalizedAmount when RawDamage <= 0).
                            HitThruster->ApplyNormalizedDamage(
                                0.f,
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
                            ApplyNonLethalBodyDamage(State.Drone, BodyDamage);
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

        // --- Thruster-loss detection (any source: random failure, impact, start-detach, projectiles) ---
        // A new loss opens the recovery window and re-evaluates torque-balanced hover feasibility.
        if (State.Drone && State.Drone->MovementComp)
        {
            const int32 LostNow = CountLostThrusters(State.Drone);
            if (LostNow > State.LastLostThrusterCount)
            {
                State.ThrusterLossTimeSec = State.TimeInEpisode;

                TArray<float> PerSlotTrims;
                bool bUsedMomentBalance = false;
                State.Drone->MovementComp->ComputeHoverTrimThrottles(PerSlotTrims, &State.bHoverFeasibleAfterFailure, &bUsedMomentBalance);
                if (State.AgentId == 0 && PerSlotTrims.Num() == DroneSchemaConstants::NumThrusterSlots)
                {
                    UE_LOG(LogTemp, Warning,
                        TEXT("[Drone AI] Agent 0 thruster loss (lost=%d) | HoverFeasible=%s Balanced=%s | Trims FL=%.3f FR=%.3f BL=%.3f BR=%.3f"),
                        LostNow,
                        State.bHoverFeasibleAfterFailure ? TEXT("YES") : TEXT("NO"),
                        bUsedMomentBalance ? TEXT("YES") : TEXT("NO"),
                        PerSlotTrims[0], PerSlotTrims[1], PerSlotTrims[2], PerSlotTrims[3]);
                }
            }
            State.LastLostThrusterCount = LostNow;
        }
        const float LossRecoveryWeight = GetThrusterLossRecoveryWeight(DroneConfig, State);

        // --- Unrecoverable thruster loss safety net ---
        // More losses than the budget, or a loss that makes hover physically impossible, is not a learnable
        // recovery scenario. End it as a Truncation (no penalty: not the policy's fault) to keep it out of the data.
        if (!State.bTerminatedThisTick && State.Drone)
        {
            const int32 LostThrusters = CountLostThrusters(State.Drone);
            if (LostThrusters > GetMaxThrusterLosses(DroneConfig) || (LostThrusters > 0 && !State.bHoverFeasibleAfterFailure))
            {
                State.bTerminatedThisTick = true;
                State.LastResetReason = "UNRECOVERABLE_THRUSTER_LOSS";
                if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Truncation; }
                else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
            }
        }

        // --- 2. Global Timeout Check ---
        if (!State.bTerminatedThisTick && DroneConfig && State.TimeInEpisode >= DroneConfig->MaxEpisodeTime)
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
                        // Penalized failure => Termination (no value bootstrap), otherwise PPO dilutes the penalty.
                        if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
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

            // Post-thruster-loss recovery window: stabilizing is the job, not progress. Re-baseline the progress
            // references every tick so the timer starts fresh from wherever the drone is when the window ends.
            if (LossRecoveryWeight > 0.f)
            {
                State.BestDistanceToTarget = distFromTarget;
                State.BestAbsZErrorCm = AbsZErrTick;
                State.TimeWithoutProgress = 0.f;
            }

            const float ProgressEpsilonCm = GetProgressDistanceEpsilonCm(DroneConfig, EpisodePhase);
            // Holding position at (or tracking) the goal is the desired behaviour, not a stall: continuous episodes
            // (Phase 4 hold, moving targets) would otherwise be terminated a few seconds after arriving.
            const bool bHoldingAtGoal = distFromTarget <= GetSuccessRadiusCm(DroneConfig) * 1.5f;
            const bool bMade3DProgress = bHoldingAtGoal || distFromTarget < (State.BestDistanceToTarget - ProgressEpsilonCm);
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
                if (State.TimeWithoutProgress >= GetNoProgressTimeoutSec(DroneConfig, EpisodePhase))
                {
                    State.bTerminatedThisTick = true;
                    State.LastResetReason = "NO_PROGRESS";
                    State.PendingReward += (DroneConfig->RewardWeights.BoundsPenalty * 0.8f);
                    // Penalized failure => Termination (no value bootstrap), otherwise PPO dilutes the penalty.
                    if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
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
        const bool bStuckCheckEnabled = (EpisodePhase == EDroneTrainingPhase::Phase3_FullDecoupling
                                      || EpisodePhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking
                                      || EpisodePhase == EDroneTrainingPhase::Phase5_ContinuousPatrol
                                      || EpisodePhase == EDroneTrainingPhase::Phase6_NavMeshCorridor);
        if (bStuckCheckEnabled && !State.bTerminatedThisTick && !State.bRecentlyReset)
        {
            float currentSpeed = State.Drone->GetVelocity().Size();
            if (LossRecoveryWeight > 0.f)
            {
                State.TimeAtLowSpeed = 0.f; // Hovering still while recovering from a thruster loss is not "stuck".
            }
            else if (currentSpeed < StuckSpeedThreshold && distFromTarget > StuckMinTargetDist)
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

        // --- 3c. Lethal drone events (fragile high-speed impact, ground damage, body HP 0) ---
        // Always consumed so stale events never leak into the next episode.
        {
            FName LethalReason = NAME_None;
            if (State.Drone->ConsumeLethalEvent(LethalReason)
                && !State.bTerminatedThisTick && !State.bRecentlyReset
                && DroneConfig && DroneConfig->bTerminateOnLethalDroneEvents)
            {
                State.bTerminatedThisTick = true;
                State.LastResetReason = FString::Printf(TEXT("DIED (%s)"), *LethalReason.ToString());
                State.PendingReward += DroneConfig->RewardWeights.CrashPenalty;
                if (bIsTraining) { State.CurrentCompletion = ELearningAgentsCompletion::Termination; }
                else { ResetAgent(State.AgentId, State.LastResetReason); continue; }
            }
        }

        // --- 4. Crash / Impact Penalty Logic ---
        if (!State.bTerminatedThisTick && !State.bRecentlyReset)
        {
            const bool bIsFlipped = GetTiltFromVerticalDeg(State.Drone) > 80.f;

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
            const float SuccessRadiusCm = DroneConfig ? FMath::Max(DroneConfig->JackpotSuccessRadiusCm, 50.f) : 200.f;

            const bool bIsFlipped = GetTiltFromVerticalDeg(State.Drone) > 70.f;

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
            float SuccessYawThreshold = (EpisodePhase == EDroneTrainingPhase::Phase1_PositionOnly)
                ? SuccessYawThresholdLoose : SuccessYawThresholdStrict;

            // bHasCorrectYaw: always true when no LookAt exists, or for Phase1_PositionOnly
            // where yaw is irrelevant — position only.
            // Phase 1 ignores yaw for success; later phases require bounded yaw error.
            bool bHasCorrectYaw = (EpisodePhase == EDroneTrainingPhase::Phase1_PositionOnly)
                ? true
                : (bHasCorrectYawInput && (YawErrForJackpotGate <= SuccessYawThreshold));

            // Success zone: drone must be within JackpotSuccessRadiusCm of target (same radius the reward uses).
            if (distToTarget < SuccessRadiusCm)
            {
                if (!bIsFlipped)
                {
                    // Drone MUST brake and stabilize (speed measured RELATIVE to the target so moving targets
                    // can be tracked) AND hold the correct yaw for the full hold time.
                    const float SpeedThreshold = GetSuccessSpeedThresholdCmSec(DroneConfig, State);
                    const float RelativeSpeed = (State.Drone->GetVelocity() - State.EpisodeTargetVelocity).Size();

                    if (RelativeSpeed < SpeedThreshold && bHasCorrectYaw)
                    {
                        State.TimeInTargetRadius += DeltaTime;

                        const float RequiredSuccessTime = DroneConfig ? DroneConfig->JackpotRequiredHoldSeconds : 2.0f;
                        if (State.TimeInTargetRadius > RequiredSuccessTime)
                        {
                            // Continuous episodes (moving look-at, moving target) keep running and pay the jackpot at most
                            // once per cooldown; Phase 5 re-targets; everything else terminates with SUCCESS.
                            const bool bContinuousEpisode = (EpisodePhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking)
                                || (State.bMovingTargetEpisode && EpisodePhase != EDroneTrainingPhase::Phase5_ContinuousPatrol);
                            const float JackpotCooldown = (DroneConfig && bContinuousEpisode)
                                ? FMath::Max(DroneConfig->PositionJackpotCooldownSec, 0.f)
                                : 0.f;
                            const bool bJackpotOnCooldown = bContinuousEpisode
                                && State.JackpotsThisEpisode > 0
                                && (State.TimeSinceLastPositionJackpot < JackpotCooldown);

                            if (!bJackpotOnCooldown)
                            {
                                State.PendingReward += DroneConfig
                                    ? DroneConfig->RewardWeights.SuccessJackpotReward
                                    : 50.f;
                                State.JackpotsThisEpisode++;
                                State.TimeSinceLastPositionJackpot = 0.f;

                                if (DroneConfig && DroneConfig->RewardWeights.TimeEfficiencyRewardScale > 0.f
                                    && !bContinuousEpisode)
                                {
                                    const float MaxEpTime = FMath::Max(DroneConfig->MaxEpisodeTime, 1.f);
                                    const float TimeRatio = FMath::Clamp(State.TimeInEpisode / MaxEpTime, 0.f, 1.f);
                                    const float EfficiencyBonus = DroneConfig->RewardWeights.TimeEfficiencyRewardScale * (1.f - TimeRatio);
                                    State.PendingReward += EfficiencyBonus;
                                }

                                if (bContinuousEpisode)
                                {
                                    State.TimeInTargetRadius = 0.f;
                                }
                                else if (EpisodePhase == EDroneTrainingPhase::Phase5_ContinuousPatrol)
                                {
                                    State.TimeInTargetRadius = 0.f;
                                    State.TimeSinceLastWaypoint = 0.f;
                                    JumpTarget(State); // also resets progress trackers (prevents a false NO_PROGRESS)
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

            if (distToTarget >= SuccessRadiusCm)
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
                const float DebugSuccessRadius = DroneConfig ? FMath::Max(DroneConfig->JackpotSuccessRadiusCm, 50.f) : 200.f;
                FColor TargetColor = (DistToDebugTarget < DebugSuccessRadius) ? FColor::Orange : FColor::Green;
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

        // Target / look-at velocity estimates for this step's observations (same method as ADroneGameplayManager).
        UpdateObservedTargetVelocities(ElapsedRLTime);

        if (bIsTraining && PPOTrainer && TrainingEnvironment)
        {
            FLearningAgentsPPOTrainingSettings TrainingSettings;
            if (bUseGPUTraining) { TrainingSettings.Device = ELearningAgentsTrainingDevice::GPU; }
            else { TrainingSettings.Device = ELearningAgentsTrainingDevice::CPU; }

            TrainingSettings.DiscountFactor = DiscountFactor;
            TrainingSettings.GaeLambda = GaeLambda;
            TrainingSettings.LearningRatePolicy = LearningRatePolicy;
            TrainingSettings.LearningRateCritic = LearningRateCritic;
            TrainingSettings.ActionEntropyWeight = ActionEntropyWeight;
            TrainingSettings.bUseGradNormMaxClipping = bUseGradNormMaxClipping;
            TrainingSettings.GradNormMax = GradNormMax;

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

        // Snapshot velocity right after observations were gathered so the next step's acceleration
        // observation spans exactly one decision interval (mirrors ADroneGameplayManager::Tick).
        for (FDroneTrainingState& State : ActiveDrones)
        {
            if (State.Drone)
            {
                if (UPrimitiveComponent* PC = State.Drone->GetPhysicsBody())
                {
                    State.PreviousVelocity = PC->GetPhysicsLinearVelocity();
                }
            }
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
        float AvgFacingTerm = 0.f;
        float AvgTiltDeg = 0.f;
        float AvgYawErrorDeg = 0.f;
        float AvgActionEffort = 0.f;
        float AvgActionDelta = 0.f;
        float AvgRecoverySignal = 0.f;
        float AvgOverspeedPenalty = 0.f;
        float AvgVelocityTracking = 0.f;
        int32 ReplayAgents = 0;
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
                AvgFacingTerm += State.LastFacingTerm;
                AvgTiltDeg += State.LastTiltDeg;
                AvgYawErrorDeg += State.LastYawErrorDeg;
                AvgActionEffort += State.LastActionEffort;
                AvgActionDelta += State.LastActionDelta;
                AvgRecoverySignal += State.LastRecoverySignal;
                AvgOverspeedPenalty += State.LastOverspeedPenalty;
                AvgVelocityTracking += State.LastVelocityTrackingScore;
                ReplayAgents += (State.EpisodePhase != CurrentTrainingPhase) ? 1 : 0;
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
            AvgFacingTerm /= (float)ValidDrones;
            AvgTiltDeg /= (float)ValidDrones;
            AvgYawErrorDeg /= (float)ValidDrones;
            AvgActionEffort /= (float)ValidDrones;
            AvgActionDelta /= (float)ValidDrones;
            AvgRecoverySignal /= (float)ValidDrones;
            AvgOverspeedPenalty /= (float)ValidDrones;
            AvgVelocityTracking /= (float)ValidDrones;
            AvgDesiredThrottle /= (float)ValidDrones;
            AvgCurrentThrottle /= (float)ValidDrones;
            AvgDesiredGimbal /= (float)ValidDrones;
            AvgCurrentGimbal /= (float)ValidDrones;
            AvgDesiredPitchGimbal /= (float)ValidDrones;
            AvgCurrentPitchGimbal /= (float)ValidDrones;
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] Phase=%d (replay agents %d/%d) AvgEpReward=%.2f RollingSuccess=%.0f%% PhaseSuccess=%.0f%% (n=%d) Episodes=%d"),
                (int32)CurrentTrainingPhase + 1, ReplayAgents, ValidDrones, ActiveAvg,
                GetRollingSuccessRate() * 100.f, GetPhaseRollingSuccessRate() * 100.f, PhaseRollingSuccesses.Num(), TotalCompletedEpisodes);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] Progress=%.1fcm/s VelTrack=%.2f YawRate=%.1fdeg/s YawErr=%.1fdeg Tilt=%.1fdeg Effort=%.3f ActDelta=%.3f Recovery=%.3f Overspeed=%.3f"),
                AvgProgressPerSec, AvgVelocityTracking, AvgYawRateDegPerSec, AvgYawErrorDeg, AvgTiltDeg, AvgActionEffort, AvgActionDelta, AvgRecoverySignal, AvgOverspeedPenalty);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] StepTerms Target=%.4f Hover=%.4f Facing=%.4f Stability=%.4f"),
                AvgTargetTerm, AvgHoverTerm, AvgFacingTerm, AvgSpinTerm);
            UE_LOG(LogTemp, Warning, TEXT("[Drone AI Telemetry] Actuator AvgAbs DesiredThrottle=%.3f CurrentThrottle=%.3f DesiredYawGimb=%.3f CurrentYawGimb=%.3f DesiredPitchGimb=%.3f CurrentPitchGimb=%.3f"),
                AvgDesiredThrottle, AvgCurrentThrottle, AvgDesiredGimbal, AvgCurrentGimbal, AvgDesiredPitchGimbal, AvgCurrentPitchGimbal);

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
                // Success = terminal SUCCESS, or a continuous episode (moving look-at / moving target / patrol)
                // that collected at least one jackpot and survived to the time limit.
                const bool bEpisodeSuccess = FinalReason.Equals(TEXT("SUCCESS"), ESearchCase::CaseSensitive)
                    || (State.JackpotsThisEpisode > 0 && FinalReason.Equals(TEXT("TIMEOUT"), ESearchCase::CaseSensitive));

                RollingEpisodeRewards.Add(State.EpisodeReward);
                RollingEpisodeSuccesses.Add(bEpisodeSuccess ? 1 : 0);

                // Forced truncations say nothing about skill; keep them out of the promotion window.
                if (!FinalReason.Equals(TEXT("OBSTACLE RESPAWN SYNC"), ESearchCase::CaseSensitive)
                    && !FinalReason.Equals(TEXT("UNRECOVERABLE_THRUSTER_LOSS"), ESearchCase::CaseSensitive))
                {
                    RecordEpisodeOutcomeForCurriculum(State, bEpisodeSuccess);
                }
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
            State.LastAbsZErrorCm = 0.f;
            State.LastXYDistToTargetCm = 0.f;
            State.Last3DDistToTargetCm = 0.f;
            State.bEpisodeStartedWithDetach = false;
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
            State.LastFacingTerm = 0.f;
            State.LastTiltDeg = 0.f;
            State.LastYawErrorDeg = 0.f;
            State.LastActionEffort = 0.f;
            State.LastActionDelta = 0.f;
            State.LastRecoverySignal = 0.f;
            State.LastOverspeedPenalty = 0.f;
            State.LastVelocityTrackingScore = 0.f;
            State.SmoothedJackpotYawErrorDeg = -1.f;
            State.JackpotsThisEpisode = 0;
            State.TimeSinceLastPositionJackpot = 0.f;
            State.ObsTargetVelocity = FVector::ZeroVector;
            State.ObsLookAtVelocity = FVector::ZeroVector;
            State.bHasPrevObsTargets = false;
            State.bMovingTargetEpisode = false;
            State.EpisodeTargetVelocity = FVector::ZeroVector;
            State.DesiredTargetVelocity = FVector::ZeroVector;
            State.TimeUntilTargetVelocityChange = 0.f;
            State.bTargetJumpsEnabled = false;
            State.TimeUntilTargetJump = 0.f;
            State.EpisodeLookAtVelocity = FVector::ZeroVector;

            // Pick this episode's curriculum phase (current, or a replay of an earlier one).
            State.EpisodePhase = SampleEpisodePhase();
            const EDroneTrainingPhase EpisodePhase = State.EpisodePhase;

            State.LastResetReason = "None";
            State.ActiveDisturbanceType = NAME_None;
            State.DisturbanceTimestampSec = -1.f;
            State.DisturbanceSlotIndex = INDEX_NONE;
            State.TimeInStableRecoveryEnvelopeSec = 0.f;
            State.RecoveryDurationSec = -1.f;
            State.bDisturbanceActive = false;
            State.bRecoveredFromDisturbance = false;
            State.bHoverFeasibleAfterFailure = true;
            // Start-detached episodes are picked up as a new loss on the first tick (count goes 0 -> 1),
            // which opens their recovery window at t ~ 0.
            State.ThrusterLossTimeSec = -1.f;
            State.LastLostThrusterCount = 0;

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
            if (EpisodePhase == EDroneTrainingPhase::Phase3_FullDecoupling)
                SpawnZOffset = FMath::RandRange(-600.f, 600.f);
            else if (EpisodePhase == EDroneTrainingPhase::Phase1_PositionOnly
                  || EpisodePhase == EDroneTrainingPhase::Phase2_FixedYaw)
                SpawnZOffset = FMath::RandRange(-100.f, 400.f); // biased upward: more room to descend
            FVector Offset(R * FMath::Cos(Theta), R * FMath::Sin(Theta), SpawnZOffset);

            // In Phase 5, the drone MUST spawn precisely at the validated NavMesh spawn 
            // location (the blue sphere) generated during initialization. Randomly offsetting 
            // the spawn point here will throw it off the NavMesh and into walls.
            // ADDED: Give it a slight aerial lift so it doesn't instantly trigger the Floor Scraping > 0.9 penalty!
            if (EpisodePhase == EDroneTrainingPhase::Phase6_NavMeshCorridor)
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
                const bool bSpeedLimitPhase = (EpisodePhase != EDroneTrainingPhase::Phase1_PositionOnly);
                if (bSpeedLimitPhase && DroneConfig && DroneConfig->MinTrainingSpeedLimit > 0.f && DroneConfig->MaxAllowedSpeed > DroneConfig->MinTrainingSpeedLimit)
                {
                    // 30% chance: unconstrained episode  |  70% chance: random limit in [Min, Max]
                    if (FMath::FRand() < 0.70f)
                    {
                        float SampleMax = DroneConfig->MaxAllowedSpeed;
                        if (EpisodePhase == EDroneTrainingPhase::Phase2_FixedYaw)
                        {
                            SampleMax = FMath::Min(SampleMax, GetPhase2MaxSampledSpeedLimitCm(DroneConfig));
                        }
                        SampleMax = FMath::Max(SampleMax, DroneConfig->MinTrainingSpeedLimit);
                        State.EpisodeSpeedLimit = FMath::RandRange(DroneConfig->MinTrainingSpeedLimit, SampleMax);
                        State.Drone->SetCommanderSpeedLimit(State.EpisodeSpeedLimit);
                    }
                    // else: leave at 0 — observations will be {0, 0}, NN learns "no limit" context
                }

                const bool bCalmPhase1 = (EpisodePhase == EDroneTrainingPhase::Phase1_PositionOnly)
                    && (!DroneConfig || DroneConfig->bEnforceCalmPhase1Baseline);
                const float MaxCalmTilt = DroneConfig ? DroneConfig->BaselinePhase1MaxSpawnTiltDeg : 5.f;
                // Regular spawn tilt stays moderate even with a generous MaxAllowedTiltDeg (recovery spawns go higher).
                const float SpawnTiltMax = DroneConfig
                    ? FMath::Clamp(DroneConfig->MaxAllowedTiltDeg - 5.f, 15.f, 40.f)
                    : 30.f;
                auto GetBiModalRandomTilt = [SpawnTiltMax]() -> float {
                    const float Magnitude = FMath::RandRange(15.f, SpawnTiltMax);
                    return FMath::RandBool() ? Magnitude : -Magnitude;
                };

                const float RandomPitch = bCalmPhase1 ? FMath::RandRange(-MaxCalmTilt, MaxCalmTilt) : GetBiModalRandomTilt();
                const float RandomRoll  = bCalmPhase1 ? FMath::RandRange(-MaxCalmTilt, MaxCalmTilt) : GetBiModalRandomTilt();
                const float RandomYaw   = FMath::RandRange(0.f, 360.f);
                FRotator SpawnRotation(RandomPitch, RandomYaw, RandomRoll);

                // Recovery spawn: large bounded total tilt about a random horizontal axis + random spin.
                const bool bRecoverySpawn = !bCalmPhase1 && DroneConfig
                    && AreDisturbancesActiveForPhase(EpisodePhase)
                    && FMath::FRand() < DroneConfig->RecoverySpawnChance;
                FVector SpawnAngularVelocityDeg = FVector::ZeroVector;
                if (bRecoverySpawn)
                {
                    const float TiltRad = FMath::DegreesToRadians(FMath::FRandRange(0.f, DroneConfig->RecoverySpawnMaxTiltDeg));
                    const FQuat YawQuat(FVector::UpVector, FMath::DegreesToRadians(RandomYaw));
                    const FQuat TiltQuat(RandomHorizontalUnitVector(), TiltRad);
                    SpawnRotation = (TiltQuat * YawQuat).Rotator();
                    SpawnAngularVelocityDeg = FMath::VRand() * FMath::FRandRange(0.f, DroneConfig->RecoverySpawnMaxAngularVelocityDegPerSec);
                }

                State.Drone->SetActorLocationAndRotation(State.SpawnLocation + Offset, SpawnRotation, false, nullptr, ETeleportType::TeleportPhysics);
                if (UPrimitiveComponent* PhysComp = State.Drone->GetPhysicsBody())
                {
                    // Domain randomization: hull mass +-MassRandomizationFraction (training only). Hover trim below
                    // is computed AFTER this so the residual action contract stays centred on the true trim.
                    if (bIsTraining && DroneConfig && DroneConfig->MassRandomizationFraction > 0.f
                        && DroneConfig->PhysicsProfile.bOverrideHullMassProperties)
                    {
                        const float Frac = FMath::FRandRange(-DroneConfig->MassRandomizationFraction, DroneConfig->MassRandomizationFraction);
                        PhysComp->SetMassOverrideInKg(NAME_None, FMath::Max(DroneConfig->PhysicsProfile.HullMassKg * (1.f + Frac), 0.1f), true);
                    }

                    PhysComp->SetPhysicsLinearVelocity(bCalmPhase1 ? FVector::ZeroVector : FVector(0.f, 0.f, -50.f));
                    PhysComp->SetPhysicsAngularVelocityInDegrees(SpawnAngularVelocityDeg);
                    // Acceleration observation must not see a fake spike from the teleport.
                    State.PreviousVelocity = PhysComp->GetPhysicsLinearVelocity();
                }

                if (bRecoverySpawn)
                {
                    State.bDisturbanceActive = true;
                    State.bRecoveredFromDisturbance = false;
                    State.ActiveDisturbanceType = TEXT("RecoverySpawn");
                    State.DisturbanceTimestampSec = 0.f;
                    State.TimeInStableRecoveryEnvelopeSec = 0.f;
                    State.RecoveryDurationSec = -1.f;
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
                    // Body health is not part of the movement reset; without this it drains across episodes until
                    // body "death" detaches all four thrusters on every later hit.
                    State.Drone->ResetBodyHealth();
                    const float ResetTrim = State.Drone->MovementComp->ComputeHoverTrimThrottle(&State.bHoverFeasibleAfterFailure);
                    State.PreviousAction = FDroneControlContract::GetNeutralPreviousActionArray(ResetTrim, UseHoverTrimResidualActionsForControl());
                    State.CurrentAction = State.PreviousAction;
                    State.RawPolicyAction = State.PreviousAction;
                    State.AppliedActuatorAction = FDroneControlContract::GetNeutralAppliedActionArray(ResetTrim);
                }

                // Optional curriculum: start some episodes with a detached thruster (disabled in calm Phase 1).
                const bool bPhase1 = (EpisodePhase == EDroneTrainingPhase::Phase1_PositionOnly);
                const bool bAllowStartDetach = DroneConfig
                    && DroneConfig->StartWithDetachedThrusterChance > 0.f
                    && (AreDisturbancesActiveForPhase(EpisodePhase)
                        || (bPhase1 && DroneConfig->bAllowStartDetachInPhase1 && !DroneConfig->bEnforceCalmPhase1Baseline));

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
            State.bUseEpisodeLookAt = (EpisodePhase != EDroneTrainingPhase::Phase1_PositionOnly);
            
            switch (EpisodePhase)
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
            
            if (EpisodePhase == EDroneTrainingPhase::Phase6_NavMeshCorridor)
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
            else if (EpisodePhase == EDroneTrainingPhase::Phase1_PositionOnly)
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
                if (EpisodePhase == EDroneTrainingPhase::Phase3_FullDecoupling
                    || EpisodePhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking)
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

            if (EpisodePhase != EDroneTrainingPhase::Phase6_NavMeshCorridor
                && EpisodePhase != EDroneTrainingPhase::Phase2_FixedYaw
                && EpisodePhase != EDroneTrainingPhase::Phase4_MovingLookAtTracking)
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
            if (EpisodePhase != EDroneTrainingPhase::Phase6_NavMeshCorridor)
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

                if (EpisodePhase != EDroneTrainingPhase::Phase1_PositionOnly)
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

            if (EpisodePhase == EDroneTrainingPhase::Phase4_MovingLookAtTracking)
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
                if (State.Drone)
                {
                    State.EpisodeLookAtTarget.Z = State.Drone->GetActorLocation().Z;
                    State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
                }
            }

            // --- Moving / re-assigned targets (BT-like). Never in Phase 6 (NavMesh carrot already moves). ---
            if (DroneConfig && EpisodePhase != EDroneTrainingPhase::Phase6_NavMeshCorridor
                && static_cast<int32>(EpisodePhase) + 1 >= DroneConfig->MovingTargetMinPhase)
            {
                State.bMovingTargetEpisode = FMath::FRand() < DroneConfig->MovingTargetEpisodeChance;
                State.TimeUntilTargetVelocityChange = 0.f; // pick a velocity on the first update

                State.bTargetJumpsEnabled = FMath::FRand() < DroneConfig->TargetJumpEpisodeChance;
                const float JumpMin = FMath::Max(DroneConfig->TargetJumpIntervalMinSec, 0.5f);
                const float JumpMax = FMath::Max(DroneConfig->TargetJumpIntervalMaxSec, JumpMin);
                State.TimeUntilTargetJump = FMath::FRandRange(JumpMin, JumpMax);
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

void ADroneTrainingManager::UpdateMovingTarget(FDroneTrainingState& State, float DeltaTime)
{
    if (!State.Drone || !DroneConfig)
    {
        return;
    }

    if (State.bMovingTargetEpisode)
    {
        State.TimeUntilTargetVelocityChange -= DeltaTime;
        if (State.TimeUntilTargetVelocityChange <= 0.f)
        {
            // Keep the target catchable: never faster than 60% of the active speed ceiling.
            const float SpeedCap = FMath::Max(0.f, FMath::Min(DroneConfig->MovingTargetMaxSpeedCmSec,
                0.6f * GetActiveSpeedCeilingCmSec(DroneConfig, State)));
            FVector Dir = FMath::VRand();
            Dir.Z *= 0.3f; // mostly horizontal, like ground/air BT targets
            Dir = Dir.GetSafeNormal();
            State.DesiredTargetVelocity = Dir * FMath::FRandRange(0.f, SpeedCap);
            State.TimeUntilTargetVelocityChange =
                FMath::Max(DroneConfig->MovingTargetVelocityChangeIntervalSec, 0.25f) * FMath::FRandRange(0.5f, 1.5f);
        }

        State.EpisodeTargetVelocity = FMath::VInterpConstantTo(State.EpisodeTargetVelocity, State.DesiredTargetVelocity,
            DeltaTime, FMath::Max(DroneConfig->MovingTargetAccelerationCmSec2, 10.f));

        FVector NewTarget = State.EpisodeTarget + State.EpisodeTargetVelocity * DeltaTime;

        // Horizontal leash around the agent's spawn cell: reflect outward velocity at the boundary.
        const float Leash = FMath::Max(MaxTargetRadius * 1.5f, 500.f);
        const FVector FromSpawnXY(NewTarget.X - State.SpawnLocation.X, NewTarget.Y - State.SpawnLocation.Y, 0.f);
        if (FromSpawnXY.SizeSquared() > FMath::Square(Leash))
        {
            const FVector N = FromSpawnXY.GetSafeNormal();
            const float Vn = FVector::DotProduct(State.EpisodeTargetVelocity, N);
            if (Vn > 0.f) { State.EpisodeTargetVelocity -= 2.f * Vn * N; }
            const float Dn = FVector::DotProduct(State.DesiredTargetVelocity, N);
            if (Dn > 0.f) { State.DesiredTargetVelocity -= 2.f * Dn * N; }
            NewTarget.X = State.SpawnLocation.X + N.X * Leash;
            NewTarget.Y = State.SpawnLocation.Y + N.Y * Leash;
        }

        // Vertical band: same floor rule as ResetAgent (manager Z + 200), ceiling 1500 cm above spawn.
        const float MinZ = GetActorLocation().Z + 200.f;
        const float MaxZ = FMath::Max(State.SpawnLocation.Z + 1500.f, MinZ + 100.f);
        if ((NewTarget.Z <= MinZ && State.EpisodeTargetVelocity.Z < 0.f) || (NewTarget.Z >= MaxZ && State.EpisodeTargetVelocity.Z > 0.f))
        {
            State.EpisodeTargetVelocity.Z = -State.EpisodeTargetVelocity.Z;
            State.DesiredTargetVelocity.Z = -State.DesiredTargetVelocity.Z;
        }
        NewTarget.Z = FMath::Clamp(NewTarget.Z, MinZ, MaxZ);

        State.EpisodeTarget = NewTarget;
    }

    if (State.bTargetJumpsEnabled)
    {
        State.TimeUntilTargetJump -= DeltaTime;
        if (State.TimeUntilTargetJump <= 0.f)
        {
            JumpTarget(State);
            const float JumpMin = FMath::Max(DroneConfig->TargetJumpIntervalMinSec, 0.5f);
            const float JumpMax = FMath::Max(DroneConfig->TargetJumpIntervalMaxSec, JumpMin);
            State.TimeUntilTargetJump = FMath::FRandRange(JumpMin, JumpMax);
        }
    }

    State.Drone->SetCommanderTargetLocation(State.EpisodeTarget);
}

void ADroneTrainingManager::JumpTarget(FDroneTrainingState& State)
{
    if (!State.Drone)
    {
        return;
    }

    const FVector DroneLoc = State.Drone->GetActorLocation();
    FVector NewTarget = DroneLoc + RandomHorizontalUnitVector() * FMath::FRandRange(MinTargetRadius, MaxTargetRadius);
    NewTarget.Z += FMath::FRandRange(-800.f, 500.f);
    NewTarget.Z = FMath::Max(NewTarget.Z, GetActorLocation().Z + 200.f);

    // Keep re-assignments near the agent's own cell so agents never drift into each other's space.
    const float Leash = FMath::Max(MaxTargetRadius * 1.5f, 500.f);
    const FVector FromSpawnXY(NewTarget.X - State.SpawnLocation.X, NewTarget.Y - State.SpawnLocation.Y, 0.f);
    if (FromSpawnXY.SizeSquared() > FMath::Square(Leash))
    {
        const FVector N = FromSpawnXY.GetSafeNormal();
        NewTarget.X = State.SpawnLocation.X + N.X * Leash;
        NewTarget.Y = State.SpawnLocation.Y + N.Y * Leash;
    }

    State.EpisodeTarget = NewTarget;
    State.EpisodeTargetVelocity = FVector::ZeroVector;
    State.DesiredTargetVelocity = FVector::ZeroVector;
    State.TimeUntilTargetVelocityChange = 0.f;

    // Phases whose look-at is "look past the target" follow the new assignment; Phase 2 (fixed north)
    // and Phase 4 (independent moving look-at) keep their own look-at.
    if (State.EpisodePhase != EDroneTrainingPhase::Phase2_FixedYaw
        && State.EpisodePhase != EDroneTrainingPhase::Phase4_MovingLookAtTracking
        && State.EpisodePhase != EDroneTrainingPhase::Phase6_NavMeshCorridor)
    {
        const float LookPastDistance = DroneConfig ? DroneConfig->LookPastTargetDistance : 1000.f;
        State.EpisodeLookAtTarget = ResolveLookPastTarget(DroneLoc, NewTarget, LookPastDistance);
        if (State.bUseEpisodeLookAt)
        {
            State.Drone->SetCommanderLookAtVector(State.EpisodeLookAtTarget);
        }
    }

    // Fresh assignment: reset progress trackers so NO_PROGRESS / STUCK / success timers restart cleanly.
    const float NewDist = FVector::Dist(DroneLoc, NewTarget);
    State.PreviousDistanceToTarget = NewDist;
    State.BestDistanceToTarget = NewDist;
    State.BestAbsZErrorCm = -1.f;
    State.TimeWithoutProgress = 0.f;
    State.TimeAtLowSpeed = 0.f;
    State.TimeInTargetRadius = 0.f;
    State.SmoothedJackpotYawErrorDeg = -1.f;

    State.Drone->SetCommanderTargetLocation(State.EpisodeTarget);
}

void ADroneTrainingManager::UpdateObservedTargetVelocities(float ElapsedStepSec)
{
    const float Dt = FMath::Max(ElapsedStepSec, KINDA_SMALL_NUMBER);
    const float JumpThreshold = DroneConfig ? DroneConfig->TargetJumpSpeedThresholdCmSec : 2500.f;

    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (!State.Drone)
        {
            continue;
        }

        if (State.bHasPrevObsTargets)
        {
            FVector TargetVel = (State.EpisodeTarget - State.PrevObsTargetWorld) / Dt;
            FVector LookAtVel = (State.EpisodeLookAtTarget - State.PrevObsLookAtWorld) / Dt;
            // Teleports / re-assignments are not motion.
            if (TargetVel.SizeSquared() > FMath::Square(JumpThreshold)) { TargetVel = FVector::ZeroVector; }
            if (LookAtVel.SizeSquared() > FMath::Square(JumpThreshold)) { LookAtVel = FVector::ZeroVector; }
            State.ObsTargetVelocity = TargetVel;
            State.ObsLookAtVelocity = LookAtVel;
        }
        else
        {
            State.ObsTargetVelocity = FVector::ZeroVector;
            State.ObsLookAtVelocity = FVector::ZeroVector;
        }

        State.PrevObsTargetWorld = State.EpisodeTarget;
        State.PrevObsLookAtWorld = State.EpisodeLookAtTarget;
        State.bHasPrevObsTargets = true;
    }
}

void ADroneTrainingManager::GetTargetVelocitiesForObs(int32 AgentId, FVector& OutTargetVelocity, FVector& OutLookAtVelocity) const
{
    OutTargetVelocity = FVector::ZeroVector;
    OutLookAtVelocity = FVector::ZeroVector;
    for (const FDroneTrainingState& State : ActiveDrones)
    {
        if (State.AgentId == AgentId)
        {
            OutTargetVelocity = State.ObsTargetVelocity;
            OutLookAtVelocity = State.ObsLookAtVelocity;
            return;
        }
    }
}

float ADroneTrainingManager::GetObservationNoiseScaleForObs() const
{
    return (bIsTraining && DroneConfig) ? FMath::Max(DroneConfig->ObservationNoiseScale, 0.f) : 0.f;
}

bool ADroneTrainingManager::AreDisturbancesActiveForPhase(EDroneTrainingPhase Phase) const
{
    if (!DroneConfig)
    {
        return false;
    }
    if (Phase == EDroneTrainingPhase::Phase1_PositionOnly && DroneConfig->bEnforceCalmPhase1Baseline)
    {
        return false;
    }
    return (static_cast<int32>(Phase) + 1) >= DroneConfig->DisturbanceMinPhase;
}

EDroneTrainingPhase ADroneTrainingManager::SampleEpisodePhase() const
{
    const int32 CurrentIdx = static_cast<int32>(CurrentTrainingPhase);
    // Phase 6 needs its NavMesh level layout and is never mixed; Phase 1 has nothing earlier to replay.
    if (!bIsTraining || CurrentTrainingPhase == EDroneTrainingPhase::Phase6_NavMeshCorridor || CurrentIdx == 0)
    {
        return CurrentTrainingPhase;
    }
    if (FMath::FRand() < PhaseReplayChance)
    {
        return static_cast<EDroneTrainingPhase>(FMath::RandRange(0, CurrentIdx - 1));
    }
    return CurrentTrainingPhase;
}

void ADroneTrainingManager::RecordEpisodeOutcomeForCurriculum(const FDroneTrainingState& State, bool bSuccess)
{
    if (State.EpisodePhase != CurrentTrainingPhase)
    {
        return; // replay episodes do not count toward promotion
    }

    PhaseRollingSuccesses.Add(bSuccess ? 1 : 0);
    const int32 Window = FMath::Max(PromotionMinEpisodes, 50);
    while (PhaseRollingSuccesses.Num() > Window)
    {
        PhaseRollingSuccesses.RemoveAt(0);
    }

    // Auto-promotion stops at Phase 5: Phase 6 requires a NavMesh corridor level, so switch to it manually.
    if (!bIsTraining || !bAutoPromotePhase
        || static_cast<int32>(CurrentTrainingPhase) >= static_cast<int32>(EDroneTrainingPhase::Phase5_ContinuousPatrol))
    {
        return;
    }

    if (PhaseRollingSuccesses.Num() >= PromotionMinEpisodes && GetPhaseRollingSuccessRate() >= PromotionSuccessRate)
    {
        const EDroneTrainingPhase OldPhase = CurrentTrainingPhase;
        CurrentTrainingPhase = static_cast<EDroneTrainingPhase>(static_cast<int32>(CurrentTrainingPhase) + 1);
        PhaseRollingSuccesses.Reset();

        const FString Msg = FString::Printf(TEXT("[Curriculum] PROMOTED %s -> %s after %d episodes (success >= %.0f%%)"),
            *GetPhaseDisplayName(OldPhase), *GetPhaseDisplayName(CurrentTrainingPhase), TotalCompletedEpisodes, PromotionSuccessRate * 100.f);
        UE_LOG(LogTemp, Warning, TEXT("%s"), *Msg);
        if (GEngine)
        {
            GEngine->AddOnScreenDebugMessage(-1, 10.f, FColor::Cyan, Msg);
        }
    }
}

float ADroneTrainingManager::GetPhaseRollingSuccessRate() const
{
    if (PhaseRollingSuccesses.IsEmpty())
    {
        return 0.f;
    }
    int32 Hits = 0;
    for (uint8 S : PhaseRollingSuccesses)
    {
        Hits += S;
    }
    return static_cast<float>(Hits) / static_cast<float>(PhaseRollingSuccesses.Num());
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

    // The Python trainer can block the game thread during sync, producing DeltaTime spikes (e.g. 2 s).
    // Clamp so a single step can never carry an anomalous reward magnitude.
    const float SafeDeltaTime = FMath::Min(RLDeltaTime, RLStepInterval * 2.0f);
    const float SuccessRadius = GetSuccessRadiusCm(DroneConfig);
    const float TiltComfort = FMath::Max(DroneConfig->TiltComfortDeg, 0.f);
    const float TiltSpan = FMath::Max(DroneConfig->MaxAllowedTiltDeg - TiltComfort, 1.f);
    const float MaxRollPitchRate = FMath::Max(DroneConfig->MaxRollPitchRateDegPerSec, 1.f);

    for (FDroneTrainingState& State : ActiveDrones)
    {
        if (!State.Drone) continue;

        const FVector DroneLoc = State.Drone->GetActorLocation();
        const FVector DroneVel = State.Drone->GetVelocity();

        // Physics glitches producing NaNs would corrupt the whole gradient pool; skip this step for the agent.
        if (DroneLoc.ContainsNaN() || DroneVel.ContainsNaN())
        {
            State.LastStepReward = 0.0f;
            continue;
        }

        const FVector Target = State.EpisodeTarget;
        const FVector ToTarget = Target - DroneLoc;
        const float TargetDist = ToTarget.Size();
        const FVector DirToTarget = (TargetDist > KINDA_SMALL_NUMBER) ? (ToTarget / TargetDist) : FVector::ZeroVector;
        const float Speed = DroneVel.Size();
        const float SpeedCeiling = FMath::Max(GetActiveSpeedCeilingCmSec(DroneConfig, State), 100.f);

        // ---------------------------------------------------------------- Navigation
        if (State.PreviousDistanceToTarget < 0.f)
        {
            State.PreviousDistanceToTarget = TargetDist;
        }
        const float ClosingSpeed = (State.PreviousDistanceToTarget - TargetDist) / FMath::Max(SafeDeltaTime, 0.0001f);
        State.PreviousDistanceToTarget = TargetDist;
        State.LastProgressPerSec = ClosingSpeed;

        const float ProgressTerm = FMath::Clamp(ClosingSpeed / SpeedCeiling, -1.f, 1.f);
        const float DistanceTerm = -TargetDist / (TargetDist + FMath::Max(W.DistanceRefCm, 50.f));

        // Desired velocity = minimum-time braking profile toward the target + the target's own velocity (moving targets).
        // v = sqrt(2 a (D - R)) capped at the speed ceiling: cruise at the limit, brake late at BrakingDeceleration
        // (requires banking ~atan(a/g)). Inside the success zone a gentle centering speed (1/s proportional) capped
        // at half the success speed gate.
        float ApproachSpeed = 0.f;
        if (TargetDist > SuccessRadius)
        {
            const float BrakingDecel = FMath::Max(DroneConfig->BrakingDecelerationCmSec2, 100.f);
            const float MinFraction = FMath::Clamp(DroneConfig->MinApproachDesiredSpeedFraction, 0.05f, 0.5f);
            const float BrakingLimitedSpeed = FMath::Sqrt(2.f * BrakingDecel * (TargetDist - SuccessRadius));
            ApproachSpeed = FMath::Clamp(BrakingLimitedSpeed, SpeedCeiling * MinFraction, SpeedCeiling);
        }
        else
        {
            ApproachSpeed = FMath::Min(TargetDist, 0.5f * GetSuccessSpeedThresholdCmSec(DroneConfig, State));
        }
        const FVector DesiredVelocity = DirToTarget * ApproachSpeed + State.EpisodeTargetVelocity;
        const float VelocityErrorRef = FMath::Max(0.3f * SpeedCeiling, 150.f);
        const float VelocityError = (DroneVel - DesiredVelocity).Size();
        // Smooth, never-flat score in (0, 1]: 1 when the velocity matches, ~0.1 at 3x the reference error.
        const float VelocityTrackingScore = 1.f / (1.f + FMath::Square(VelocityError / VelocityErrorRef));

        const float PrecisionTerm = (TargetDist < SuccessRadius) ? FMath::Square(1.f - TargetDist / SuccessRadius) : 0.f;

        float OverspeedTerm = 0.f;
        if (State.EpisodeSpeedLimit > 1.f)
        {
            const float LimitWithGrace = State.EpisodeSpeedLimit * (1.f + FMath::Max(DroneConfig->OverspeedGraceFraction, 0.f));
            if (Speed > LimitWithGrace)
            {
                const float Ratio = FMath::Clamp((Speed - LimitWithGrace) / State.EpisodeSpeedLimit, 0.f,
                    FMath::Max(DroneConfig->OverspeedMaxRatio, 0.5f));
                OverspeedTerm = FMath::Square(Ratio);
            }
        }

        // ---------------------------------------------------------------- Heading
        float YawErrorDeg = 0.f;
        const FVector DesiredLookDir = ResolveDesiredLookDir2D(State.Drone, State, &YawErrorDeg);
        const float SignedYawErrRad = DroneHeadingObjective::GetSignedHorizontalFacingErrorRadians(State.Drone, DesiredLookDir);

        const float UpZ = FMath::Clamp(State.Drone->GetActorUpVector().Z, -1.f, 1.f);
        const float Uprightness = FMath::Clamp(UpZ, 0.f, 1.f);
        // Facing is only faded once tilt exceeds MaxAllowedTiltDeg (UpZ below cos(MaxAllowed)), so banking hard to
        // accelerate / brake costs no heading reward.
        const float CosMaxAllowedTilt = FMath::Max(FMath::Cos(FMath::DegreesToRadians(FMath::Clamp(DroneConfig->MaxAllowedTiltDeg, 5.f, 80.f))), 0.05f);
        const float FacingUprightGate = FMath::Clamp(UpZ / CosMaxAllowedTilt, 0.f, 1.f);
        const float FacingTerm = FMath::Cos(SignedYawErrRad) * FacingUprightGate;

        // Yaw-rate target = feed-forward desired heading rate + proportional correction of the remaining error.
        // Penalizing deviation from it replaces the old spin / heading-drift penalties without taxing real turns.
        const float DesiredHeadingRateDeg = DroneHeadingObjective::GetDesiredHeadingRateDegPerSec(
            State.Drone, DroneVel, State.bUseEpisodeLookAt, State.EpisodeLookAtTarget, State.EpisodeLookAtVelocity,
            State.EpisodeTarget, State.EpisodeTargetVelocity);
        const float YawRateTargetDeg = FMath::Clamp(
            DesiredHeadingRateDeg + 2.0f * FMath::RadiansToDegrees(SignedYawErrRad), -180.f, 180.f);

        float WorldYawRateDeg = 0.f;
        float RollPitchRateDeg = 0.f;
        if (UPrimitiveComponent* PhysBody = State.Drone->GetPhysicsBody())
        {
            const FVector WorldAngVelDeg = PhysBody->GetPhysicsAngularVelocityInDegrees();
            WorldYawRateDeg = WorldAngVelDeg.Z;
            const FVector LocalAngVelDeg = PhysBody->GetComponentTransform().InverseTransformVectorNoScale(WorldAngVelDeg);
            RollPitchRateDeg = FVector2D(LocalAngVelDeg.X, LocalAngVelDeg.Y).Size();
        }
        State.LastYawRateDegPerSec = FMath::Abs(WorldYawRateDeg);
        const float YawRateErrorTerm = FMath::Min(FMath::Square((WorldYawRateDeg - YawRateTargetDeg) / 180.f), 4.f);

        // ---------------------------------------------------------------- Stability
        const float TiltDeg = GetTiltFromVerticalDeg(State.Drone);
        const float TiltTerm = FMath::Min(FMath::Square(FMath::Max(0.f, TiltDeg - TiltComfort) / TiltSpan), 4.f);
        const float AngularRateTerm = FMath::Min(FMath::Square(RollPitchRateDeg / MaxRollPitchRate), 4.f);
        const float AliveTerm = (TiltDeg < 90.f) ? 1.f : 0.f;

        // Post-thruster-loss recovery window. Inside it: stabilize first (recovery reward on, navigation / facing /
        // action-rate faded out). It fades linearly, and afterwards the reward is exactly the intact one. Paying the
        // recovery reward for the whole episode made hovering in place on 3 thrusters a net-positive local optimum.
        const float LossRecoveryWeight = GetThrusterLossRecoveryWeight(DroneConfig, State);
        const float NavigationScale = 1.f - LossRecoveryWeight;

        float RecoveryTerm = 0.f;
        if (LossRecoveryWeight > 0.f && State.bHoverFeasibleAfterFailure)
        {
            RecoveryTerm = LossRecoveryWeight * Uprightness
                * (1.f - FMath::Clamp(RollPitchRateDeg / MaxRollPitchRate, 0.f, 1.f));
        }

        // ---------------------------------------------------------------- Actuation
        // Skip only the very first decision after reset (previous action is the neutral reset vector).
        float ActionDelta = 0.f;
        const int32 ActionCount = FMath::Min(State.CurrentAction.Num(), State.PreviousAction.Num());
        if (State.TimeSinceReset > RLStepInterval * 1.5f && ActionCount > 0)
        {
            for (int32 a = 0; a < ActionCount; ++a)
            {
                ActionDelta += FMath::Abs(State.CurrentAction[a] - State.PreviousAction[a]);
            }
            ActionDelta /= static_cast<float>(ActionCount);
        }
        // Advance the previous-action buffer (also feeds the PreviousAction observation).
        State.PreviousAction = State.CurrentAction;

        float EffortTerm = 0.f;
        {
            const TArray<float>& EffortSource = (State.AppliedActuatorAction.Num() >= DroneSchemaConstants::NumThrusterSlots)
                ? State.AppliedActuatorAction : State.CurrentAction;
            const int32 ThrottleCount = FMath::Min(DroneSchemaConstants::NumThrusterSlots, EffortSource.Num());
            for (int32 t = 0; t < ThrottleCount; ++t)
            {
                EffortTerm += FMath::Square(FMath::Clamp(EffortSource[t], 0.f, 1.f));
            }
            if (ThrottleCount > 0)
            {
                EffortTerm /= static_cast<float>(ThrottleCount);
            }
        }

        // ---------------------------------------------------------------- Sum (per-second rate)
        // Time cost outside the goal: each extra second away from the target costs reward, so the fastest
        // stable approach (banking to accelerate / brake) is optimal instead of a slow, comfortable drift.
        const float OutsideGoalTerm = (TargetDist > SuccessRadius) ? 1.f : 0.f;
        const float TargetRate = NavigationScale * (W.VelocityTrackingFactor * VelocityTrackingScore
            + W.ProgressFactor * ProgressTerm
            + W.DistanceFactor * DistanceTerm
            + W.OutsideGoalTimePenalty * OutsideGoalTerm);
        const float HoverRate = W.PrecisionFactor * PrecisionTerm + W.AliveBonus * AliveTerm;
        const float FacingRate = NavigationScale * W.FacingFactor * FacingTerm;
        const float StabilityRate = W.TiltPenaltyFactor * TiltTerm
            + W.AngularRatePenaltyFactor * AngularRateTerm
            + W.YawRateErrorPenaltyFactor * YawRateErrorTerm;
        const float RecoveryRate = W.DetachedRecoveryRewardFactor * RecoveryTerm;
        // Large, sudden corrections are exactly what a fresh thruster loss needs: fade the action-rate penalty in.
        const float ActuationRate = NavigationScale * W.ActionRatePenaltyFactor * ActionDelta + W.EffortPenaltyFactor * EffortTerm;
        const float OverspeedRate = W.OverspeedPenaltyFactor * OverspeedTerm;

        float r = TargetRate + HoverRate + FacingRate + StabilityRate + RecoveryRate + ActuationRate + OverspeedRate;
        const float PerStepClamp = FMath::Max(DroneConfig->MaxPerStepRewardMagnitude, 1.f);
        r = FMath::Clamp(r, -PerStepClamp, PerStepClamp);

        // Continuous rate * step interval, plus discrete payouts accumulated since the last step.
        State.LastStepReward = (r * SafeDeltaTime) + State.PendingReward;
        if (!FMath::IsFinite(State.LastStepReward))
        {
            State.LastStepReward = 0.f;
        }

        // ---------------------------------------------------------------- Telemetry
        State.LastTargetTerm = TargetRate * SafeDeltaTime;
        State.LastHoverTerm = HoverRate * SafeDeltaTime;
        State.LastFacingTerm = FacingRate * SafeDeltaTime;
        State.LastSpinTerm = StabilityRate * SafeDeltaTime;
        State.LastRecoverySignal = RecoveryRate * SafeDeltaTime;
        State.LastOverspeedPenalty = OverspeedTerm;
        State.LastVelocityTrackingScore = VelocityTrackingScore;
        State.LastTiltDeg = TiltDeg;
        State.LastYawErrorDeg = YawErrorDeg;
        State.LastActionEffort = EffortTerm;
        State.LastActionDelta = ActionDelta;
        State.LastAbsZErrorCm = FMath::Abs(ToTarget.Z);
        State.LastXYDistToTargetCm = FVector::Dist2D(DroneLoc, Target);
        State.Last3DDistToTargetCm = TargetDist;

        if (bLogRewardComponents && State.AgentId == 0) // Agent 0 only to avoid console flood
        {
            DrawDebugString(GetWorld(), DroneLoc + FVector(0, 0, 150),
                FString::Printf(TEXT("Rwd %.3f | Tgt %.2f Hov %.2f Face %.2f Stab %.2f Act %.2f"),
                    State.LastStepReward, TargetRate, HoverRate, FacingRate, StabilityRate, ActuationRate),
                nullptr, FColor::White, SafeDeltaTime);
        }

        // NOTE: PreviousVelocity is snapshotted in Tick() AFTER RunTraining/RunInference gathers observations.
        // Snapshotting it here (before observation gathering) made the acceleration observation always zero.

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

    UE_LOG(LogTemp, Warning, TEXT("  Curriculum      : DisturbancesFromPhase=%d | MovingTargetsFromPhase=%d | AutoPromote=%s (>=%.0f%% over %d eps) | Replay=%.0f%%"),
        DroneConfig ? DroneConfig->DisturbanceMinPhase : 0,
        DroneConfig ? DroneConfig->MovingTargetMinPhase : 0,
        bAutoPromotePhase ? TEXT("ON") : TEXT("OFF"), PromotionSuccessRate * 100.f, PromotionMinEpisodes, PhaseReplayChance * 100.f);
    UE_LOG(LogTemp, Warning, TEXT("  PPO             : Gamma=%.4f Lambda=%.2f LRpi=%.6f LRv=%.5f Entropy=%.5f GradClip=%s(%.2f) | ThrustScalesWithHealth=%s"),
        DiscountFactor, GaeLambda, LearningRatePolicy, LearningRateCritic, ActionEntropyWeight,
        bUseGradNormMaxClipping ? TEXT("ON") : TEXT("OFF"), GradNormMax,
        (DroneConfig && DroneConfig->bScaleMaxThrustWithHealth) ? TEXT("YES") : TEXT("NO"));

    if (CurrentTrainingPhase == EDroneTrainingPhase::Phase1_PositionOnly && DroneConfig && !DroneConfig->bEnforceCalmPhase1Baseline
        && (Wind > 0.f || FailChance > 0.f || StartDetach > 0.f || ImpactChance > 0.f))
    {
        UE_LOG(LogTemp, Error,
            TEXT("[BaselineGuard] Phase 1 disturbances are ACTIVE (bEnforceCalmPhase1Baseline=false). Enable it for a calm hover/position baseline."));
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

    const float AbsTilt = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(PhysBody->GetUpVector().Z, -1.f, 1.f)));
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