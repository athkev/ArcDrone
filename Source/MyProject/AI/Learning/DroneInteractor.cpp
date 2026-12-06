#include "DroneInteractor.h"
#include "DronePolicyEpisodeState.h"
#include "LearningAgentsObservations.h"
#include "LearningAgentsActions.h"
#include "LearningAgentsManager.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneMovementComponent.h"
#include "MyProject/AI/Drone/ThrusterComponent.h"
#include "MyProject/AI/Drone/DroneSensorComponent.h"
#include "DroneTrainingManager.h"
#include "MyProject/AI/Drone/DroneHeadingObjective.h"

void UDroneInteractor::SpecifyAgentObservation_Implementation(FLearningAgentsObservationSchemaElement& OutObservationSchemaElement, ULearningAgentsObservationSchema* InObservationSchema)
{
    // Observation Buffer (46 floats total):
    // 14 Kinematics/Local (target dir/dist/z-dist + gravity + local/z-velocity + roll/pitch ang vel only)
    // + 4 Thruster Operational (0/1) + 8 Current Actuator State
    // + 3 Closest obstacle (body-space unit direction toward impact; (1,1,1) = no hit)
    // + 3 Local desired heading + 1 LookAt Flag
    // + 3 Local Acceleration + 8 Previous Actions
    // + 1 NormalizedSpeedLimit + 1 SpeedOverBudget
    OutObservationSchemaElement = ULearningAgentsObservations::SpecifyContinuousObservation(InObservationSchema, 46, 1.0f, TEXT("DroneObservation"));
}

void UDroneInteractor::GatherAgentObservation_Implementation(FLearningAgentsObservationObjectElement& OutObservationObjectElement, ULearningAgentsObservationObject* InObservationObject, const int32 AgentId)
{
    ADronePawn* Drone = Cast<ADronePawn>(GetAgent(AgentId));
    if (Drone)
    {
        TArray<float> Obs;
        Obs.Init(0.0f, 46);
        int32 Index = 0;

        const IDronePolicyEpisodeState* EpisodeState = Cast<const IDronePolicyEpisodeState>(GetOuter());
        FVector NavTargetWorld       = FVector::ZeroVector;
        FVector NavLookAtWorld       = FVector::ZeroVector;
        bool    bNavExplicitLookAt   = false;
        float   NavEpisodeSpeedLimit = 0.f;
        const bool bUseTrainingNav = EpisodeState
            && EpisodeState->GetTrainingNavigationForObs(AgentId, NavTargetWorld, NavLookAtWorld, bNavExplicitLookAt, NavEpisodeSpeedLimit);

        FVector TargetLoc = Drone->GetActorLocation();
        if (bUseTrainingNav)
        {
            TargetLoc = NavTargetWorld;
        }
        else if (Drone->HasCommanderTarget())
        {
            TargetLoc = Drone->GetCommanderTargetLocation();
        }

        FTransform DroneTransform = Drone->GetActorTransform();
        
        float MaxSpeedForObs = EpisodeState ? EpisodeState->GetMaxAllowedSpeedForObs() : 2000.f;

        // 1.1 Target Direction (Compass) [3 floats]
        FVector WorldDelta = TargetLoc - Drone->GetActorLocation();
        float Distance = WorldDelta.Size();
        FVector Direction = Distance > KINDA_SMALL_NUMBER ? (WorldDelta / Distance) : FVector::ForwardVector;
        
        FVector LocalDir = DroneTransform.InverseTransformVectorNoScale(Direction);
        Obs[Index++] = LocalDir.X; // -1 to 1: Front/Behind
        Obs[Index++] = LocalDir.Y; // -1 to 1: Right/Left
        Obs[Index++] = LocalDir.Z; // -1 to 1: Up/Down

        // 1.2 Target Proximity (Depth) [1 float]
        // 1.0 = exactly at target, 0.0 = >= MaxDist away
        float MaxDist = FMath::Max(MaxSpeedForObs, 1000.f);
        Obs[Index++] = 1.0f - FMath::Clamp(Distance / MaxDist, 0.0f, 1.0f);

        // 1.2b World Z Distance Error [1 float]
        // Positive = target is above, Negative = target is below
        Obs[Index++] = FMath::Clamp(WorldDelta.Z / MaxDist, -1.0f, 1.0f);

        // 1.3 Gravity Vector (IMU Tilt Sensor) [3 floats]
        // Tells the NN exactly where "Down" is relative to its current rotation.
        FVector LocalGravity = DroneTransform.InverseTransformVectorNoScale(FVector::DownVector);
        Obs[Index++] = LocalGravity.X; // -1 to 1
        Obs[Index++] = LocalGravity.Y; // -1 to 1
        Obs[Index++] = LocalGravity.Z; // -1 to 1

        UPrimitiveComponent* PrimComp = Cast<UPrimitiveComponent>(Drone->GetRootComponent());
        FVector PhysicsVelocity = PrimComp ? PrimComp->GetPhysicsLinearVelocity() : FVector::ZeroVector;

        // 2. Local Velocity [3 floats]
        FVector LocalVelocity = DroneTransform.InverseTransformVectorNoScale(PhysicsVelocity);
        Obs[Index++] = LocalVelocity.X / MaxSpeedForObs;
        Obs[Index++] = LocalVelocity.Y / MaxSpeedForObs;
        Obs[Index++] = LocalVelocity.Z / MaxSpeedForObs;

        // 2b. World Z Velocity [1 float]
        // Positive = climbing, Negative = falling
        Obs[Index++] = FMath::Clamp(PhysicsVelocity.Z / MaxSpeedForObs, -1.0f, 1.0f);

        // 3. Local Angular Velocity (roll/pitch rate only) [2 floats]
        FVector WorldAngVel = PrimComp ? PrimComp->GetPhysicsAngularVelocityInDegrees() : FVector::ZeroVector;
        FVector LocalAngVel = DroneTransform.InverseTransformVectorNoScale(WorldAngVel);
        Obs[Index++] = LocalAngVel.X / 100.f;
        Obs[Index++] = LocalAngVel.Y / 100.f;   

        // 4. Thruster operational [4 floats] — 1 if motor can produce thrust, else 0
        TArray<UThrusterComponent*> Thrusters;
        Drone->GetComponents<UThrusterComponent>(Thrusters);
        for (int32 i = 0; i < 4; i++)
        {
            const bool bOp = (i < Thrusters.Num()) && Thrusters[i] && Thrusters[i]->IsOperational();
            Obs[Index++] = bOp ? 1.0f : 0.0f;
        }

        // 5. Current interpolated actuator state [8 floats]
        // [0..3] current throttle, [4..7] current gimbal in movement thruster-slot order.
        TArray<float> CurrentThrottles;
        TArray<float> CurrentGimbals;
        if (Drone->MovementComp)
        {
            Drone->MovementComp->GetCurrentActuatorState(CurrentThrottles, CurrentGimbals);
        }
        for (int32 i = 0; i < 4; i++)
        {
            Obs[Index++] = (i < CurrentThrottles.Num()) ? CurrentThrottles[i] : 0.0f;
        }
        for (int32 i = 0; i < 4; i++)
        {
            Obs[Index++] = (i < CurrentGimbals.Num()) ? CurrentGimbals[i] : 0.0f;
        }

        // 6. Closest obstacle from 16 rays [3 floats] — unit direction in body space toward impact;
        //     sentinel (1,1,1) when no ray hits (clear sky).
        FVector LocalClosestObstacle(1.f, 1.f, 1.f);
        if (UDroneSensorComponent* Sensor = Drone->FindComponentByClass<UDroneSensorComponent>())
        {
            FHitResult ClosestHit;
            if (Sensor->GetClosestProximityHit(ClosestHit))
            {
                FVector TowardWorld = ClosestHit.ImpactPoint - Drone->GetActorLocation();
                if (!TowardWorld.Normalize())
                {
                    TowardWorld = (ClosestHit.TraceEnd - ClosestHit.TraceStart).GetSafeNormal();
                }
                FVector LocalUnit = DroneTransform.InverseTransformVectorNoScale(TowardWorld);
                if (!LocalUnit.Normalize())
                {
                    LocalUnit = TowardWorld;
                }
                LocalClosestObstacle.X = FMath::Clamp(LocalUnit.X, -1.0f, 1.0f);
                LocalClosestObstacle.Y = FMath::Clamp(LocalUnit.Y, -1.0f, 1.0f);
                LocalClosestObstacle.Z = FMath::Clamp(LocalUnit.Z, -1.0f, 1.0f);
            }
        }
        Obs[Index++] = LocalClosestObstacle.X;
        Obs[Index++] = LocalClosestObstacle.Y;
        Obs[Index++] = LocalClosestObstacle.Z;

        // 7. Desired horizontal heading in body space [3 floats] + HasLookAt [1 float]
        FVector LookAtWorld = FVector::ZeroVector;
        bool bHasLookAt = false;
        if (bUseTrainingNav)
        {
            bHasLookAt     = bNavExplicitLookAt;
            LookAtWorld    = NavLookAtWorld;
        }
        else
        {
            bHasLookAt = Drone->GetCommanderLookAtTarget(LookAtWorld);
        }
        const FVector DesiredLookDir = DroneHeadingObjective::GetDesiredFacingDirectionXY(Drone, bHasLookAt, LookAtWorld, TargetLoc);
        const FVector LocalDesiredHeading = DroneTransform.InverseTransformVectorNoScale(DesiredLookDir);
        Obs[Index++] = FMath::Clamp(LocalDesiredHeading.X, -1.0f, 1.0f);
        Obs[Index++] = FMath::Clamp(LocalDesiredHeading.Y, -1.0f, 1.0f);
        Obs[Index++] = FMath::Clamp(LocalDesiredHeading.Z, -1.0f, 1.0f);
        Obs[Index++] = bHasLookAt ? 1.0f : 0.0f; // Flag ON/OFF

        // 8. Local Acceleration [3 floats]
        FVector PrevVelocity = EpisodeState ? EpisodeState->GetPreviousVelocityForObs(AgentId) : FVector::ZeroVector;
        const float ObsDeltaTime = FMath::Max(EpisodeState ? EpisodeState->GetObservationDeltaTimeForObs() : (1.0f / 20.0f), KINDA_SMALL_NUMBER);
        FVector LocalAcceleration = DroneTransform.InverseTransformVectorNoScale((PhysicsVelocity - PrevVelocity) / ObsDeltaTime);
        Obs[Index++] = LocalAcceleration.X / (MaxSpeedForObs * 2.f);
        Obs[Index++] = LocalAcceleration.Y / (MaxSpeedForObs * 2.f);
        Obs[Index++] = LocalAcceleration.Z / (MaxSpeedForObs * 2.f);

        // 9. Previous Action Feedback [8 floats]
        TArray<float> PrevAction = EpisodeState ? EpisodeState->GetPreviousActionForObs(AgentId) : TArray<float>();
        for (int32 j = 0; j < 8; j++)
        {
            Obs[Index++] = (j < PrevAction.Num()) ? PrevAction[j] : 0.0f;
        }

        // 10. Speed Limit Command [2 floats]
        // NormalizedSpeedLimit: fraction of SpeedNormalizationCeiling (episode limit in training; BT in gameplay).
        //   0.0 = no limit (full throttle allowed), 1.0 = limit equals the ceiling.
        // SpeedOverBudget: (current / limit) - 1, clamped [-1,1].
        //   Positive = over budget, negative = under. The NN learns to reduce throttle when positive.
        // SpeedNormalizationCeiling dynamically matches MaxAllowedSpeed from the manager.
        {
            float SpeedNormalizationCeiling = MaxSpeedForObs;
            float CmdLimit = bUseTrainingNav ? NavEpisodeSpeedLimit : Drone->GetCommanderSpeedLimit(); // 0 = no limit
            float NormalizedLimit = (CmdLimit > 0.f)
                ? FMath::Clamp(CmdLimit / FMath::Max(SpeedNormalizationCeiling, 1.f), 0.f, 1.f)
                : 0.f;

            float SpeedOverBudget = 0.f;
            if (CmdLimit > 1.f) // Limit is active
            {
                float CurrentSpd = PrimComp ? PrimComp->GetPhysicsLinearVelocity().Size() : 0.f;
                SpeedOverBudget = FMath::Clamp((CurrentSpd / CmdLimit) - 1.f, -1.f, 1.f);
            }

            Obs[Index++] = NormalizedLimit;
            Obs[Index++] = SpeedOverBudget;
        }

        // CRITICAL FIX: Sanitize the observation array. If ANY NaN slipped through physics (e.g., collisions),
        // we forcefully zero out the index before passing it to the neural network to prevent catastrophic gradient corruption.
        for (int32 k = 0; k < Obs.Num(); k++)
        {
            if (!FMath::IsFinite(Obs[k]) || FMath::IsNaN(Obs[k]))
            {
                Obs[k] = 0.0f;
            }
            else
            {
                // Global anti-gradient-explosion clamp. Prevents Unreal's physical collision spasms from
                // producing 1,000,000+ sensory spikes that instantly brick the Policy/Critic weights!
                Obs[k] = FMath::Clamp(Obs[k], -5.0f, 5.0f);
            }
        }

        OutObservationObjectElement = ULearningAgentsObservations::MakeContinuousObservation(InObservationObject, Obs, TEXT("DroneObservation"));
    }
}

void UDroneInteractor::SpecifyAgentAction_Implementation(FLearningAgentsActionSchemaElement& OutActionSchemaElement, ULearningAgentsActionSchema* InActionSchema)
{
    // max 4 thrusters + max 4 gimbals = 8 floats
    OutActionSchemaElement = ULearningAgentsActions::SpecifyContinuousAction(InActionSchema, 8, 1.0f, TEXT("DroneAction"));
}

void UDroneInteractor::PerformAgentAction_Implementation(const ULearningAgentsActionObject* InActionObject, const FLearningAgentsActionObjectElement& InActionObjectElement, const int32 AgentId)
{
    ADronePawn* Drone = Cast<ADronePawn>(GetAgent(AgentId));
    if (Drone && Drone->MovementComp)
    {
        TArray<float> Actions;
        Actions.Init(0.f, 8); // CRITICAL: UE5 requires pre-allocating the OutAction buffer!
        ULearningAgentsActions::GetContinuousAction(Actions, InActionObject, InActionObjectElement, TEXT("DroneAction"));
        
        if (Actions.Num() == 8)
        {


            // Dynamic action parsing based on actual morphological shape
            int32 ActualThrusters = Drone->MovementComp->GetThrusterCount();
            
            TArray<float> Throttles;
            TArray<float> Gimbals;
            
            for(int i = 0; i < ActualThrusters; i++) 
            {
                // We ensure no out of bounds access, even if drone has less setup
                if (i < 4) {
                    float SafeThrottle = (!FMath::IsFinite(Actions[i]) || FMath::IsNaN(Actions[i])) ? 0.f : Actions[i];
                    float SafeGimbal = (!FMath::IsFinite(Actions[4+i]) || FMath::IsNaN(Actions[4+i])) ? 0.f : Actions[4+i];
                    
                    ADroneTrainingManager* LocalTrainingManager = Cast<ADroneTrainingManager>(GetOuter());
                    // INFERENCE NOISE KICKSTART: Inject 5% micro-variance when deterministic inference is stuck at dead-zero speeds.
                    if (LocalTrainingManager && !LocalTrainingManager->IsTraining() && Drone->GetVelocity().Size() < 50.f)
                    {
                        SafeThrottle += FMath::RandRange(-0.05f, 0.05f);
                        SafeGimbal += FMath::RandRange(-0.05f, 0.05f);
                    }

                    float ClampedThrottle = FMath::Clamp(SafeThrottle, 0.f, 1.f);
                    float ClampedGimbal = FMath::Clamp(SafeGimbal, -1.f, 1.f);

                    Throttles.Add(ClampedThrottle);
                    Gimbals.Add(ClampedGimbal);

                    // Clamp in the original array so the Observer / Jitter penalty doesn't penalize hidden states!
                    Actions[i] = ClampedThrottle;
                    Actions[4+i] = ClampedGimbal;
                }
            }

            // Only feed the dynamic size the Drone's movement component actually expects
            Drone->MovementComp->SetDesiredThrottles(Throttles);
            Drone->MovementComp->SetDesiredGimbalTargets(Gimbals);

            if (AgentId == 0)
            {
                UDroneSensorComponent* Sensor = Drone->FindComponentByClass<UDroneSensorComponent>();
                TArray<float> Readings;
                if (Sensor) { Sensor->GetProximityReadings(Readings); }
                float WorstCase = Readings.Num() > 16 ? Readings[16] : 0.0f;
                //if (WorstCase > 0.4f)
                //{
                //    FString Dbg = FString::Printf(TEXT("Agent0 Obstacle (%.2f)! Actions [T1:%.2f, T2:%.2f, T3:%.2f, T4:%.2f] Gimbals [G1:%.2f, G2:%.2f, G3:%.2f, G4:%.2f]"), 
                //        WorstCase, Actions[0], Actions[1], Actions[2], Actions[3], Actions[4], Actions[5], Actions[6], Actions[7]);
                //    GEngine->AddOnScreenDebugMessage(-1, 0.1f, FColor::Cyan, Dbg);
                //    UE_LOG(LogTemp, Warning, TEXT("%s"), *Dbg);
                //}   
            }
            
            if (IDronePolicyEpisodeState* EpisodeState = Cast<IDronePolicyEpisodeState>(GetOuter()))
            {
                EpisodeState->StoreAgentActionForObs(AgentId, Actions);
            }
        }
    }
}
