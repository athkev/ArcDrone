#include "DroneAIController.h"
#include "BrainComponent.h"
#include "Perception/AIPerceptionComponent.h"
#include "Perception/AISenseConfig_Sight.h"
#include "Perception/AISense_Sight.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/BlackboardData.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Object.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Bool.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Vector.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Float.h"
#include "BrainComponent.h"
#include "DrawDebugHelpers.h"
#include "GameFramework/Pawn.h"
#include "Kismet/GameplayStatics.h"
#include "DronePawn.h"
#include "DroneMovementComponent.h"
#include "DroneWeaponComponent.h"
#include "MyProject/AI/Learning/DroneGameplayManager.h"

ADroneAIController::ADroneAIController()
{
	PrimaryActorTick.bCanEverTick = true;

	DronePerceptionComp = CreateDefaultSubobject<UAIPerceptionComponent>(TEXT("DronePerceptionComp"));
	SightConfig = CreateDefaultSubobject<UAISenseConfig_Sight>(TEXT("DroneSightConfig"));
	SetPerceptionComponent(*DronePerceptionComp);
	EnsurePerceptionConfigured();
}

void ADroneAIController::BindPerceptionDelegateIdempotent()
{
	if (DronePerceptionComp)
	{
		DronePerceptionComp->OnTargetPerceptionUpdated.RemoveDynamic(this, &ADroneAIController::OnTargetPerceptionUpdated);
		DronePerceptionComp->OnTargetPerceptionUpdated.AddDynamic(this, &ADroneAIController::OnTargetPerceptionUpdated);
	}
}

void ADroneAIController::ResetPerceptionAndBlackboardState()
{
	ActiveTarget = nullptr;
	bCurrentlySeesTarget = false;
	bLostSightTimerRunning = false;
	TimeSinceLostVision = 0.f;
	LastSeenTargetLocation = FVector::ZeroVector;
	LastSeenTargetVelocity = FVector::ZeroVector;
	LastSeenTimestamp = -1.f;
	bLoggedMissingGameplayManager = false;

	if (UBlackboardComponent* BB = GetBlackboardComponent())
	{
		BB->ClearValue(TargetActorKeyName);
		BB->SetValueAsBool(CanSeeTargetKeyName, false);
		BB->SetValueAsBool(TEXT("CanSeeTarget"), false);
		BB->SetValueAsBool(TEXT("bHasLineOfSight"), false);
		BB->SetValueAsFloat(LostTargetElapsedSecondsKeyName, 0.f);
		BB->SetValueAsFloat(TargetActorDistanceKeyName, 0.f);
		BB->ClearValue(LastKnownLocationKeyName);
		BB->ClearValue(PredictedInvestigateLocationKeyName);
		BB->ClearValue(MoveTargetLocationKeyName);
		BB->SetValueAsFloat(MoveTargetDistanceToTargetKeyName, 0.f);
	}
}

bool ADroneAIController::ValidateBlackboardContract(const UBlackboardData* BBAsset) const
{
	if (!BBAsset)
	{
		return false;
	}

	auto CheckKey = [BBAsset, this](FName KeyName, TSubclassOf<UBlackboardKeyType> ExpectedClass, const TCHAR* TypeLabel) -> bool
	{
		const FBlackboard::FKey KeyId = BBAsset->GetKeyID(KeyName);
		if (KeyId == FBlackboard::InvalidKey)
		{
			UE_LOG(LogTemp, Error, TEXT("[DroneAI:%s] Blackboard '%s' missing required key '%s' (%s)."),
				*GetName(), *BBAsset->GetName(), *KeyName.ToString(), TypeLabel);
			return false;
		}
		TSubclassOf<UBlackboardKeyType> ActualClass = BBAsset->GetKeyType(KeyId);
		if (ExpectedClass && (!ActualClass || !ActualClass->IsChildOf(ExpectedClass)))
		{
			UE_LOG(LogTemp, Error, TEXT("[DroneAI:%s] Blackboard key '%s' type mismatch (expected %s)."),
				*GetName(), *KeyName.ToString(), TypeLabel);
			return false;
		}
		return true;
	};

	bool bAllValid = true;
	bAllValid &= CheckKey(TargetActorKeyName, UBlackboardKeyType_Object::StaticClass(), TEXT("Object/Actor"));
	bAllValid &= CheckKey(WeaponReadyKeyName, UBlackboardKeyType_Bool::StaticClass(), TEXT("Bool"));
	bAllValid &= CheckKey(CanSeeTargetKeyName, UBlackboardKeyType_Bool::StaticClass(), TEXT("Bool"));
	bAllValid &= CheckKey(LastKnownLocationKeyName, UBlackboardKeyType_Vector::StaticClass(), TEXT("Vector"));
	bAllValid &= CheckKey(PredictedInvestigateLocationKeyName, UBlackboardKeyType_Vector::StaticClass(), TEXT("Vector"));
	bAllValid &= CheckKey(LostTargetElapsedSecondsKeyName, UBlackboardKeyType_Float::StaticClass(), TEXT("Float"));
	bAllValid &= CheckKey(TargetActorDistanceKeyName, UBlackboardKeyType_Float::StaticClass(), TEXT("Float"));
	bAllValid &= CheckKey(MoveTargetLocationKeyName, UBlackboardKeyType_Vector::StaticClass(), TEXT("Vector"));
	bAllValid &= CheckKey(MoveTargetDistanceToTargetKeyName, UBlackboardKeyType_Float::StaticClass(), TEXT("Float"));
	return bAllValid;
}

void ADroneAIController::BeginPlay()
{
	Super::BeginPlay();

	EnsurePerceptionConfigured();
	BindPerceptionDelegateIdempotent();
	ResetPerceptionAndBlackboardState();
	if (const UBlackboardComponent* BB = GetBlackboardComponent())
	{
		bBlackboardContractValid = ValidateBlackboardContract(BB->GetBlackboardAsset());
	}
}

void ADroneAIController::OnPossess(APawn* InPawn)
{
	Super::OnPossess(InPawn);

	EnsurePerceptionConfigured();
	BindPerceptionDelegateIdempotent();
	ResetPerceptionAndBlackboardState();
	if (const UBlackboardComponent* BB = GetBlackboardComponent())
	{
		bBlackboardContractValid = ValidateBlackboardContract(BB->GetBlackboardAsset());
	}
}

void ADroneAIController::HandleControlledPawnDeath()
{
	if (UBrainComponent* Brain = GetBrainComponent())
	{
		Brain->StopLogic(TEXT("Pawn died"));
	}
	StopMovement();
	ClearFocus(EAIFocusPriority::Gameplay);

	ResetPerceptionAndBlackboardState();
	if (DronePerceptionComp)
	{
		DronePerceptionComp->ForgetAll();
		DronePerceptionComp->Deactivate();
	}

	SetActorTickEnabled(false);
}

void ADroneAIController::OnUnPossess()
{
	ResetPerceptionAndBlackboardState();
	Super::OnUnPossess();
}

bool ADroneAIController::InitializeBlackboard(UBlackboardComponent& BlackboardComp, UBlackboardData& BlackboardAsset)
{
	const bool bOk = Super::InitializeBlackboard(BlackboardComp, BlackboardAsset);
	if (bOk)
	{
		bBlackboardContractValid = ValidateBlackboardContract(&BlackboardAsset);
		ResetPerceptionAndBlackboardState();
	}
	return bOk;
}

void ADroneAIController::ClearInvalidTarget()
{
	ActiveTarget = nullptr;
	bCurrentlySeesTarget = false;
	bLostSightTimerRunning = false;
	TimeSinceLostVision = LostTargetPatrolTimeoutSeconds;

	if (UBlackboardComponent* BB = GetBlackboardComponent())
	{
		BB->ClearValue(TargetActorKeyName);
		BB->SetValueAsBool(CanSeeTargetKeyName, false);
		BB->SetValueAsBool(TEXT("CanSeeTarget"), false);
		BB->SetValueAsBool(TEXT("bHasLineOfSight"), false);
		BB->SetValueAsFloat(LostTargetElapsedSecondsKeyName, TimeSinceLostVision);
		BB->SetValueAsFloat(TargetActorDistanceKeyName, 0.f);
	}
}

void ADroneAIController::OnTargetPerceptionUpdated(AActor* Actor, FAIStimulus Stimulus)
{
	if (!Actor || !IsValid(Actor) || !GetBlackboardComponent())
	{
		return;
	}

	if (Stimulus.Type != UAISense::GetSenseID<UAISense_Sight>())
	{
		return;
	}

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
	else if (ActiveTarget == Actor)
	{
		bCurrentlySeesTarget = false;
		TimeSinceLostVision = 0.f;
		bLostSightTimerRunning = true;
		const bool bHasValidLastSeen = LastSeenTimestamp >= 0.f;
		const FVector KnownLocation = bHasValidLastSeen ? LastSeenTargetLocation : Stimulus.StimulusLocation;
		WritePerceptionToBlackboard(Actor, false, KnownLocation);
	}
}

void ADroneAIController::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	APawn* ControlledPawn = GetPawn();
	if (!SightConfig || !DronePerceptionComp)
	{
		EnsurePerceptionConfigured();
	}

	if (!ControlledPawn)
	{
		return;
	}

	// Guard against targets destroyed mid-chase or mid-investigate.
	if (ActiveTarget && (!IsValid(ActiveTarget) || ActiveTarget->IsActorBeingDestroyed()))
	{
		ClearInvalidTarget();
	}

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

		// Two-layer control diagnostic: if BT is actively commanding a drone while no GameplayManager is driving inference, warn loudly.
		const UBrainComponent* Brain = GetBrainComponent();
		const bool bBrainActive = Brain && Brain->IsRunning() && !Brain->IsPaused();
		if (bBrainActive && Drone->HasCommanderTarget())
		{
			ADroneGameplayManager* GManager = Drone->RegisteredGameplayManager
				? Drone->RegisteredGameplayManager
				: Cast<ADroneGameplayManager>(UGameplayStatics::GetActorOfClass(GetWorld(), ADroneGameplayManager::StaticClass()));
			const bool bInferenceHealthy = GManager && GManager->IsPolicyReady() && GManager->IsDroneRegistered(Drone);
			if (!bInferenceHealthy && !bLoggedMissingGameplayManager)
			{
				bLoggedMissingGameplayManager = true;
				const FDronePilotDiagnosticReport Report = BuildPilotDiagnosticReport();
				UE_LOG(LogTemp, Error, TEXT("[DroneTwoLayerControl] BT is active on '%s' but learned pilot inference is NOT running! %s"),
					*Drone->GetName(), *Report.Summary);
			}
		}
	}

	if (UBlackboardComponent* BB = GetBlackboardComponent())
	{
		const FVector MoveTarget = BB->GetValueAsVector(MoveTargetLocationKeyName);
		AActor* TargetActor = Cast<AActor>(BB->GetValueAsObject(TargetActorKeyName));
		if (TargetActor && (!IsValid(TargetActor) || TargetActor->IsActorBeingDestroyed()))
		{
			BB->ClearValue(TargetActorKeyName);
			TargetActor = nullptr;
		}
		if (!MoveTarget.IsNearlyZero() && TargetActor)
		{
			const float Distance = FVector::Dist(TargetActor->GetActorLocation(), MoveTarget);
			BB->SetValueAsFloat(MoveTargetDistanceToTargetKeyName, Distance);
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

		const float Distance = FVector::Dist(ControlledPawn->GetActorLocation(), LastKnownLocation);
		GetBlackboardComponent()->SetValueAsFloat(TargetActorDistanceKeyName, Distance);
	}
	else if (bLostSightTimerRunning && !bCurrentlySeesTarget && GetBlackboardComponent())
	{
		TimeSinceLostVision += DeltaTime;
		GetBlackboardComponent()->SetValueAsFloat(LostTargetElapsedSecondsKeyName, TimeSinceLostVision);

		if (TimeSinceLostVision < LostTargetPatrolTimeoutSeconds)
		{
			const float Distance = FVector::Dist(ControlledPawn->GetActorLocation(), LastSeenTargetLocation);
			GetBlackboardComponent()->SetValueAsFloat(TargetActorDistanceKeyName, Distance);
		}

		if (TimeSinceLostVision >= LostTargetPatrolTimeoutSeconds)
		{
			ClearInvalidTarget();
		}
	}
	else if (!ActiveTarget && !bCurrentlySeesTarget && GetBlackboardComponent()
		&& TimeSinceLostVision >= LostTargetPatrolTimeoutSeconds - KINDA_SMALL_NUMBER)
	{
		TimeSinceLostVision += DeltaTime;
		GetBlackboardComponent()->SetValueAsFloat(LostTargetElapsedSecondsKeyName, TimeSinceLostVision);
	}

	if (bDrawDetectionCone && ControlledPawn && SightConfig)
	{
		const FVector Origin = ControlledPawn->GetActorLocation();
		const FVector Forward = ControlledPawn->GetActorForwardVector();
		const float Range = SightConfig->SightRadius;
		const float HalfAngleRadians = FMath::DegreesToRadians(SightConfig->PeripheralVisionAngleDegrees);
		const FColor ConeColor = bCurrentlySeesTarget ? FColor::Red : FColor::Green;

		DrawDebugCone(GetWorld(), Origin, Forward, Range, HalfAngleRadians, HalfAngleRadians, 12, ConeColor, false, 0.12f, 0, 2.0f);
	}

	if (bDrawLastSeenDebug && ControlledPawn && LastSeenTimestamp >= 0.f)
	{
		const FVector Predicted = ComputePredictedInvestigateLocation(LastSeenTargetLocation);
		DrawDebugSphere(GetWorld(), LastSeenTargetLocation, 35.f, 8, FColor::Blue, false, 0.12f, 0, 1.5f);
		DrawDebugSphere(GetWorld(), Predicted, 28.f, 8, FColor::Cyan, false, 0.12f, 0, 1.5f);
		DrawDebugLine(GetWorld(), LastSeenTargetLocation, Predicted, FColor::Cyan, false, 0.12f, 0, 1.0f);
	}
}

FDronePilotDiagnosticReport ADroneAIController::BuildPilotDiagnosticReport() const
{
	FDronePilotDiagnosticReport R;
	const ADronePawn* Drone = Cast<ADronePawn>(GetPawn());
	R.bControllerPossessesPawn = (Drone != nullptr);

	const UBrainComponent* Brain = GetBrainComponent();
	R.bBrainRunning = Brain && Brain->IsRunning() && !Brain->IsPaused();

	const UBlackboardComponent* BB = GetBlackboardComponent();
	R.bBlackboardValid = (BB != nullptr);
	R.bBlackboardKeysValid = bBlackboardContractValid;

	ADroneGameplayManager* GManager = nullptr;
	if (Drone && Drone->RegisteredGameplayManager)
	{
		GManager = Drone->RegisteredGameplayManager;
	}
	else if (GetWorld())
	{
		GManager = Cast<ADroneGameplayManager>(UGameplayStatics::GetActorOfClass(GetWorld(), ADroneGameplayManager::StaticClass()));
	}

	R.bGameplayManagerPresent = (GManager != nullptr);
	R.bPolicyReady = GManager && GManager->IsPolicyReady();
	R.bDroneRegisteredForInference = GManager && Drone && GManager->IsDroneRegistered(Drone);
	R.bThrusterLayoutValid = Drone && Drone->MovementComp && Drone->MovementComp->HasValidFourSlotLayout();

	const double NowSec = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;
	if (Drone && Drone->GetLastInferenceTimestampSec() >= 0.0)
	{
		R.LastInferenceAgeSec = NowSec - Drone->GetLastInferenceTimestampSec();
	}
	if (Drone && Drone->MovementComp && Drone->MovementComp->GetLastForceApplicationTimestampSec() >= 0.0)
	{
		R.bMovementApplyingForces = (NowSec - Drone->MovementComp->GetLastForceApplicationTimestampSec()) < 0.25;
	}

	R.Summary = FString::Printf(
		TEXT("Possessed=%s Brain=%s BB=%s BBKeys=%s GM=%s Policy=%s Reg=%s Slots=%s Forces=%s InfAge=%.2fs"),
		R.bControllerPossessesPawn ? TEXT("OK") : TEXT("NO"),
		R.bBrainRunning ? TEXT("RUN") : TEXT("STOP"),
		R.bBlackboardValid ? TEXT("OK") : TEXT("NO"),
		R.bBlackboardKeysValid ? TEXT("OK") : TEXT("ERR"),
		R.bGameplayManagerPresent ? TEXT("YES") : TEXT("MISSING"),
		R.bPolicyReady ? TEXT("READY") : TEXT("NOT_READY"),
		R.bDroneRegisteredForInference ? TEXT("YES") : TEXT("NO"),
		R.bThrusterLayoutValid ? TEXT("4/4") : TEXT("INVALID"),
		R.bMovementApplyingForces ? TEXT("ACTIVE") : TEXT("IDLE"),
		R.LastInferenceAgeSec);
	return R;
}

bool ADroneAIController::IsValidDetectionTarget(const AActor* Actor) const
{
	if (!Actor || !IsValid(Actor) || Actor->IsActorBeingDestroyed())
	{
		return false;
	}

	if (TargetRequiredTag.IsNone())
	{
		return true;
	}

	if (Actor->ActorHasTag(TargetRequiredTag))
	{
		return true;
	}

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
		SightConfig = NewObject<UAISenseConfig_Sight>(this, TEXT("DroneSightConfigRuntime"));
	}

	if (!SightConfig)
	{
		return;
	}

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
	const FVector Velocity = LastSeenTargetVelocity;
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
	const bool bStillHasVisual = ActiveTarget && IsValid(ActiveTarget) && bCurrentlySeesTarget && HasLineOfSightToTarget(ControlledPawn, ActiveTarget);
	if (bStillHasVisual)
	{
		BB->SetValueAsVector(LastKnownLocationKeyName, ValidSource);
		BB->SetValueAsVector(PredictedInvestigateLocationKeyName, ComputePredictedInvestigateLocation(ValidSource));

		const float Distance = FVector::Dist(ControlledPawn->GetActorLocation(), ActiveTarget->GetActorLocation());
		BB->SetValueAsFloat(TargetActorDistanceKeyName, Distance);
		return;
	}

	TimeSinceLostVision = 0.f;
	bCurrentlySeesTarget = false;
	bLostSightTimerRunning = true;
	if (OptionalSourceActor && IsValid(OptionalSourceActor))
	{
		ActiveTarget = OptionalSourceActor;
	}

	WritePerceptionToBlackboard(OptionalSourceActor, false, ValidSource);
	BB->SetValueAsFloat(LostTargetElapsedSecondsKeyName, 0.f);
}
