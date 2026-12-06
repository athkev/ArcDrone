#include "DroneAIController.h"
#include "Perception/AIPerceptionComponent.h"
#include "Perception/AISenseConfig_Sight.h"
#include "Perception/AISense_Sight.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "DrawDebugHelpers.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "UObject/UObjectGlobals.h"
#include "DronePawn.h"
#include "DroneWeaponComponent.h"

ADroneAIController::ADroneAIController()
{
    PrimaryActorTick.bCanEverTick = true;

    DronePerceptionComp = CreateDefaultSubobject<UAIPerceptionComponent>(TEXT("DronePerceptionComp"));
    SightConfig = CreateDefaultSubobject<UAISenseConfig_Sight>(TEXT("DroneSightConfig"));
    SetPerceptionComponent(*DronePerceptionComp);
    EnsurePerceptionConfigured();
}

void ADroneAIController::BeginPlay()
{
	Super::BeginPlay();

	EnsurePerceptionConfigured();

	if (DronePerceptionComp)
	{
		DronePerceptionComp->OnTargetPerceptionUpdated.AddDynamic(this, &ADroneAIController::OnTargetPerceptionUpdated);
	}

	if (UBlackboardComponent* BB = GetBlackboardComponent())
	{
		BB->SetValueAsFloat(LostTargetElapsedSecondsKeyName, 0.f);
	}
	bLostSightTimerRunning = false;
	TimeSinceLostVision = 0.f;
}

void ADroneAIController::OnTargetPerceptionUpdated(AActor* Actor, FAIStimulus Stimulus)
{
	if (!Actor || !GetBlackboardComponent()) return;

	// Only process sight stimuli
	if (Stimulus.Type != UAISense::GetSenseID<UAISense_Sight>()) return;

	// Accept actors with the required tag OR the actual player pawn.
	// This avoids false negatives when the player actor is not manually tagged.
	if (!IsValidDetectionTarget(Actor))
	{
		return;
	}

	if (Stimulus.WasSuccessfullySensed())
	{
		bCurrentlySeesTarget = true;
		ActiveTarget = Actor;
		TimeSinceLostVision = 0.f;
		bLostSightTimerRunning = false;
		CacheTargetKinematics(Actor);
		WritePerceptionToBlackboard(Actor, true, Actor->GetActorLocation());
	}
	else
	{
		// Sight was lost
		if (ActiveTarget == Actor)
		{
			bCurrentlySeesTarget = false;
			TimeSinceLostVision = 0.f;
			bLostSightTimerRunning = true;
			const bool bHasValidLastSeen = LastSeenTimestamp >= 0.f;
			const FVector KnownLocation = bHasValidLastSeen ? LastSeenTargetLocation : Stimulus.StimulusLocation;
			WritePerceptionToBlackboard(Actor, false, KnownLocation);
		}
	}
}

void ADroneAIController::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	APawn* ControlledPawn = GetPawn();
	// Keep config alive even if a BP instance reset the pointer.
	if (!SightConfig || !DronePerceptionComp)
	{
		EnsurePerceptionConfigured();
	}

	if (!ControlledPawn)
	{
		return;
	}

	if (ControlledPawn)
	{
		// Force the controller rotation to match the drone mesh's facing
		SetControlRotation(ControlledPawn->GetActorRotation());

		if (ADronePawn* Drone = Cast<ADronePawn>(ControlledPawn))
		{
			if (UDroneWeaponComponent* Weapon = Drone->GetWeaponComponent())
			{
				if (UBlackboardComponent* BB = GetBlackboardComponent())
				{
					BB->SetValueAsBool(WeaponReadyKeyName, !Weapon->IsCoolingDown());
				}
			}
		}

		if (UBlackboardComponent* BB = GetBlackboardComponent())
		{
			FVector MoveTarget = BB->GetValueAsVector(MoveTargetLocationKeyName);
			AActor* TargetActor = Cast<AActor>(BB->GetValueAsObject(TargetActorKeyName));
			if (!MoveTarget.IsNearlyZero() && TargetActor)
			{
				float Distance = FVector::Dist(TargetActor->GetActorLocation(), MoveTarget);
				BB->SetValueAsFloat(MoveTargetDistanceToTargetKeyName, Distance);
			}
		}
	}

	if (ActiveTarget && bCurrentlySeesTarget && GetBlackboardComponent())
	{
		if (!HasLineOfSightToTarget(ControlledPawn, ActiveTarget))
		{
			bCurrentlySeesTarget = false;
			bLostSightTimerRunning = true;
			TimeSinceLostVision = 0.f;
			const bool bHasValidLastSeen = LastSeenTimestamp >= 0.f;
			const FVector KnownLocation = bHasValidLastSeen ? LastSeenTargetLocation : ActiveTarget->GetActorLocation();
			WritePerceptionToBlackboard(ActiveTarget, false, KnownLocation);
		}
	}

	if (ActiveTarget && bCurrentlySeesTarget && GetBlackboardComponent())
	{
		TimeSinceLostVision = 0.f;
		bLostSightTimerRunning = false;
		GetBlackboardComponent()->SetValueAsFloat(LostTargetElapsedSecondsKeyName, 0.f);
		CacheTargetKinematics(ActiveTarget);
		const FVector LastKnownLocation = ActiveTarget->GetActorLocation();
		GetBlackboardComponent()->SetValueAsVector(LastKnownLocationKeyName, LastKnownLocation);
		GetBlackboardComponent()->SetValueAsVector(
			PredictedInvestigateLocationKeyName,
			ComputePredictedInvestigateLocation(LastKnownLocation));
			
		float Distance = FVector::Dist(ControlledPawn->GetActorLocation(), LastKnownLocation);
		GetBlackboardComponent()->SetValueAsFloat(TargetActorDistanceKeyName, Distance);
	}
	else if (bLostSightTimerRunning && !bCurrentlySeesTarget && GetBlackboardComponent())
	{
		// Timer keeps climbing after TargetActor is cleared only after timeout; until then ActiveTarget may still be set.
		TimeSinceLostVision += DeltaTime;
		GetBlackboardComponent()->SetValueAsFloat(LostTargetElapsedSecondsKeyName, TimeSinceLostVision);
		
		if (TimeSinceLostVision < LostTargetPatrolTimeoutSeconds)
		{
			float Distance = FVector::Dist(ControlledPawn->GetActorLocation(), LastSeenTargetLocation);
			GetBlackboardComponent()->SetValueAsFloat(TargetActorDistanceKeyName, Distance);
		}

		if (TimeSinceLostVision >= LostTargetPatrolTimeoutSeconds)
		{
			ActiveTarget = nullptr;
			bLostSightTimerRunning = false;
			TimeSinceLostVision = LostTargetPatrolTimeoutSeconds;
			GetBlackboardComponent()->ClearValue(TargetActorKeyName);
			GetBlackboardComponent()->SetValueAsBool(CanSeeTargetKeyName, false);
			GetBlackboardComponent()->SetValueAsFloat(LostTargetElapsedSecondsKeyName, TimeSinceLostVision);
		}
	}
	else if (!ActiveTarget && !bCurrentlySeesTarget && GetBlackboardComponent()
		&& TimeSinceLostVision >= LostTargetPatrolTimeoutSeconds - KINDA_SMALL_NUMBER)
	{
		// Patrol phase after timeout: keep advancing time so the blackboard key updates every tick
		// (BT decorators/observers that watch for changes were stuck while the value held at exactly 15).
		TimeSinceLostVision += DeltaTime;
		GetBlackboardComponent()->SetValueAsFloat(LostTargetElapsedSecondsKeyName, TimeSinceLostVision);
	}

	if (bDrawDetectionCone && ControlledPawn && SightConfig)
	{
		const FVector Origin = ControlledPawn->GetActorLocation();
		const FVector Forward = ControlledPawn->GetActorForwardVector();
		const float Range = SightConfig->SightRadius;
		const float HalfAngleRadians = FMath::DegreesToRadians(SightConfig->PeripheralVisionAngleDegrees);
		
		FColor ConeColor = bCurrentlySeesTarget ? FColor::Red : FColor::Green;

		// Use a persistent line life and thickness to ensure visibility
		DrawDebugCone(
			GetWorld(),
			Origin,
			Forward,
			Range,
			HalfAngleRadians,
			HalfAngleRadians,
			12, // Fewer segments for better performance
			ConeColor,
			false,
			0.12f,
			0,
			2.0f // Increased thickness
		);
	}

	if (bDrawLastSeenDebug && ControlledPawn && LastSeenTimestamp >= 0.f)
	{
		const FVector Predicted = ComputePredictedInvestigateLocation(LastSeenTargetLocation);
		DrawDebugSphere(GetWorld(), LastSeenTargetLocation, 35.f, 8, FColor::Blue, false, 0.12f, 0, 1.5f);
		DrawDebugSphere(GetWorld(), Predicted, 28.f, 8, FColor::Cyan, false, 0.12f, 0, 1.5f);
		DrawDebugLine(GetWorld(), LastSeenTargetLocation, Predicted, FColor::Cyan, false, 0.12f, 0, 1.0f);
	}
}

bool ADroneAIController::IsValidDetectionTarget(const AActor* Actor) const
{
	if (!Actor)
	{
		return false;
	}

	// If no tag is requested, keep original behavior (all actors are eligible).
	if (TargetRequiredTag.IsNone())
	{
		return true;
	}

	// Explicit tag wins first.
	if (Actor->ActorHasTag(TargetRequiredTag))
	{
		return true;
	}

	// Fallback for common setup: player pawn without actor tags.
	const APawn* CandidatePawn = Cast<APawn>(Actor);
	return CandidatePawn && CandidatePawn->IsPlayerControlled();
}

void ADroneAIController::EnsurePerceptionConfigured()
{
	if (!DronePerceptionComp)
	{
		return;
	}

	if (!SightConfig)
	{
		// Runtime fallback for BP instances where the config pointer became null.
		SightConfig = NewObject<UAISenseConfig_Sight>(this, TEXT("DroneSightConfigRuntime"));
	}

	if (!SightConfig)
	{
		return;
	}

	// Apply expected defaults every time we configure.
	SightConfig->SightRadius = 3000.f;
	SightConfig->LoseSightRadius = 3500.f;
	SightConfig->PeripheralVisionAngleDegrees = 60.f;
	SightConfig->SetMaxAge(5.f);
	SightConfig->AutoSuccessRangeFromLastSeenLocation = 0.f;
	SightConfig->DetectionByAffiliation.bDetectEnemies = true;
	SightConfig->DetectionByAffiliation.bDetectNeutrals = true;
	SightConfig->DetectionByAffiliation.bDetectFriendlies = true;

	DronePerceptionComp->ConfigureSense(*SightConfig);
	DronePerceptionComp->SetDominantSense(SightConfig->GetSenseImplementation());
}

void ADroneAIController::WritePerceptionToBlackboard(AActor* SensedActor, bool bCanSee, const FVector& KnownLocation)
{
	UBlackboardComponent* BB = GetBlackboardComponent();
	if (!BB)
	{
		return;
	}

	if (bCanSee)
	{
		bLostSightTimerRunning = false;
		TimeSinceLostVision = 0.f;
	}

	BB->SetValueAsObject(TargetActorKeyName, SensedActor);
	BB->SetValueAsBool(CanSeeTargetKeyName, bCanSee);
	BB->SetValueAsVector(LastKnownLocationKeyName, KnownLocation);
	BB->SetValueAsVector(
		PredictedInvestigateLocationKeyName,
		ComputePredictedInvestigateLocation(KnownLocation));
	BB->SetValueAsFloat(LostTargetElapsedSecondsKeyName, bCanSee ? 0.f : TimeSinceLostVision);

	// Compatibility writes for behavior trees using alternate bool key naming.
	BB->SetValueAsBool(TEXT("CanSeeTarget"), bCanSee);
	BB->SetValueAsBool(TEXT("bHasLineOfSight"), bCanSee);
}

void ADroneAIController::CacheTargetKinematics(AActor* Actor)
{
	if (!Actor)
	{
		return;
	}

	LastSeenTargetLocation = Actor->GetActorLocation();
	LastSeenTargetVelocity = Actor->GetVelocity();
	LastSeenTimestamp = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.f;
}

FVector ADroneAIController::ComputePredictedInvestigateLocation(const FVector& FromLocation) const
{
	FVector Velocity = LastSeenTargetVelocity;
	if (Velocity.SizeSquared() <= KINDA_SMALL_NUMBER)
	{
		return FromLocation;
	}

	const FVector PredictionOffset = Velocity * FMath::Max(0.f, LostSightPredictionTime);
	const FVector ClampedOffset = PredictionOffset.GetClampedToMaxSize(FMath::Max(0.f, MaxPredictionDistance));
	return FromLocation + ClampedOffset;
}

bool ADroneAIController::HasLineOfSightToTarget(const APawn* ControlledPawn, const AActor* TargetActor) const
{
	if (!ControlledPawn || !TargetActor || !GetWorld())
	{
		return false;
	}

	const FVector TraceStart = ControlledPawn->GetActorLocation() + FVector(0.f, 0.f, 80.f);
	const FVector TraceEnd = TargetActor->GetActorLocation() + FVector(0.f, 0.f, 80.f);

	FHitResult Hit;
	FCollisionQueryParams QueryParams(SCENE_QUERY_STAT(DroneLineOfSight), false);
	QueryParams.AddIgnoredActor(ControlledPawn);
	QueryParams.AddIgnoredActor(TargetActor);
	return !GetWorld()->LineTraceSingleByChannel(Hit, TraceStart, TraceEnd, ECC_Visibility, QueryParams);
}

void ADroneAIController::ReportDamageSense(const FVector& ShotSourceLocation, AActor* OptionalSourceActor)
{
	const FVector ValidSource = ShotSourceLocation.IsNearlyZero() ? LastSeenTargetLocation : ShotSourceLocation;
	UBlackboardComponent* BB = GetBlackboardComponent();
	if (!BB)
	{
		return;
	}

	const APawn* ControlledPawn = GetPawn();
	const bool bStillHasVisual = ActiveTarget && bCurrentlySeesTarget && HasLineOfSightToTarget(ControlledPawn, ActiveTarget);
	if (bStillHasVisual)
	{
		// Keep combat perception state intact, but refresh investigation memory anchor from damage source.
		BB->SetValueAsVector(LastKnownLocationKeyName, ValidSource);
		BB->SetValueAsVector(PredictedInvestigateLocationKeyName, ComputePredictedInvestigateLocation(ValidSource));
		
		float Distance = FVector::Dist(ControlledPawn->GetActorLocation(), ActiveTarget->GetActorLocation());
		BB->SetValueAsFloat(TargetActorDistanceKeyName, Distance);
		return;
	}

	TimeSinceLostVision = 0.f;
	bCurrentlySeesTarget = false;
	bLostSightTimerRunning = true;
	if (OptionalSourceActor)
	{
		ActiveTarget = OptionalSourceActor;
	}

	WritePerceptionToBlackboard(OptionalSourceActor, false, ValidSource);
	BB->SetValueAsFloat(LostTargetElapsedSecondsKeyName, 0.f);
}
