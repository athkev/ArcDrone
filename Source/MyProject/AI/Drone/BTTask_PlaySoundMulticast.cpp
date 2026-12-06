#include "BTTask_PlaySoundMulticast.h"
#include "AIController.h"
#include "MyProject/AI/Drone/DronePawn.h"

UBTTask_PlaySoundMulticast::UBTTask_PlaySoundMulticast()
{
	NodeName = "Play Sound (Multicast)";
	bNotifyTick = false;
}

EBTNodeResult::Type UBTTask_PlaySoundMulticast::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	if (!Sound)
	{
		return EBTNodeResult::Failed;
	}

	AAIController* Controller = OwnerComp.GetAIOwner();
	if (!Controller)
	{
		return EBTNodeResult::Failed;
	}

	ADronePawn* Drone = Cast<ADronePawn>(Controller->GetPawn());
	if (!Drone || !Drone->HasAuthority())
	{
		return EBTNodeResult::Failed;
	}

	const FVector Location = Drone->GetActorLocation() + LocationOffset;
	Drone->Multicast_PlaySoundAtLocation(Sound, Location, VolumeMultiplier, PitchMultiplier);

	return EBTNodeResult::Succeeded;
}
