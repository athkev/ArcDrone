#include "BTTask_DroneAttackBurst.h"
#include "AIController.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Bool.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Object.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneWeaponComponent.h"

UBTTask_DroneAttackBurst::UBTTask_DroneAttackBurst()
{
	NodeName = "Drone Attack Burst";
	bNotifyTick = true;
	bCreateNodeInstance = true;

	TargetActorKey.SelectedKeyName = TEXT("TargetActor");
	CanSeeTargetKey.SelectedKeyName = TEXT("bCanSeeTarget");
	CanSeeTargetKey.AddBoolFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_DroneAttackBurst, CanSeeTargetKey));
}

EBTNodeResult::Type UBTTask_DroneAttackBurst::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	bAttackStarted = false;
	AttackActiveElapsed = 0.f;
	return EBTNodeResult::InProgress;
}

void UBTTask_DroneAttackBurst::TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	AAIController* AI = OwnerComp.GetAIOwner();
	ADronePawn* Drone = AI ? Cast<ADronePawn>(AI->GetPawn()) : nullptr;
	const EObjectFlags InvalidFlags = RF_ClassDefaultObject | RF_ArchetypeObject;
	UDroneWeaponComponent* WeaponComp = nullptr;
	if (Drone)
	{
		WeaponComp = Drone->GetWeaponComponent();
		if ((!WeaponComp || WeaponComp->GetOwner() != Drone || WeaponComp->HasAnyFlags(InvalidFlags)))
		{
			if (UDroneWeaponComponent* RuntimeWeapon = Drone->FindComponentByClass<UDroneWeaponComponent>())
			{
				if (RuntimeWeapon->GetOwner() == Drone && !RuntimeWeapon->HasAnyFlags(InvalidFlags))
				{
					WeaponComp = RuntimeWeapon;
				}
			}
		}
	}

	if (!BB || !Drone || !WeaponComp)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const bool bCanSeeTarget = BB->GetValueAsBool(CanSeeTargetKey.SelectedKeyName);
	AActor* const TargetActor = Cast<AActor>(BB->GetValueAsObject(TargetActorKey.SelectedKeyName));
	if (!TargetActor)
	{
		WeaponComp->StopAttack();
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	Drone->SetCommanderLookAtActor(TargetActor);

	if (!bAttackStarted && bRequireVisibleTargetToStartBurst && !bCanSeeTarget)
	{
		WeaponComp->StopAttack();
		if (bFailImmediatelyWhenCannotStart)
		{
			FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		}
		return;
	}

	if (!bAttackStarted && bRequireTargetInWeaponRangeToStart)
	{
		const float DistToTarget = FVector::Dist(Drone->GetActorLocation(), TargetActor->GetActorLocation());
		if (DistToTarget > WeaponComp->GetMaxRange())
		{
			if (bFailImmediatelyWhenCannotStart)
			{
				FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
			}
			return;
		}
	}

	if (!bAttackStarted)
	{
		if (!WeaponComp->CanBeginAttack())
		{
			if (bWaitForCooldownWhenInRange)
			{
				return;
			}
			if (bFailImmediatelyWhenCannotStart)
			{
				FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
			}
			return;
		}

		if (WeaponComp->CanBeginAttack())
		{
			if (WeaponComp->StartAttack(TargetActor))
			{
				bAttackStarted = true;
			}
		}
		return;
	}

	if (!WeaponComp->IsAttackActive())
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Succeeded);
		return;
	}

	AttackActiveElapsed += DeltaSeconds;
	if (AttackActiveElapsed >= MaxAttackActiveSeconds)
	{
		WeaponComp->ForceResetState();
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
	}
}

EBTNodeResult::Type UBTTask_DroneAttackBurst::AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	AAIController* AI = OwnerComp.GetAIOwner();
	if (ADronePawn* Drone = AI ? Cast<ADronePawn>(AI->GetPawn()) : nullptr)
	{
		if (UDroneWeaponComponent* WeaponComp = Drone->GetWeaponComponent())
		{
			WeaponComp->StopAttack();
		}
	}
	bAttackStarted = false;
	AttackActiveElapsed = 0.f;
	return EBTNodeResult::Aborted;
}

