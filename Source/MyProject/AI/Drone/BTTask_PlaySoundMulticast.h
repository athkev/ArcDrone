#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "Sound/SoundBase.h"
#include "BTTask_PlaySoundMulticast.generated.h"

/**
 * Runs on server-only BT; multicasts PlaySoundAtLocation on the drone pawn so all clients hear it.
 */
UCLASS()
class MYPROJECT_API UBTTask_PlaySoundMulticast : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_PlaySoundMulticast();

	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Sound")
	USoundBase* Sound = nullptr;

	/** Added to the drone pawn world location. */
	UPROPERTY(EditAnywhere, Category = "Sound")
	FVector LocationOffset = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, Category = "Sound", meta = (ClampMin = "0.0"))
	float VolumeMultiplier = 1.f;

	UPROPERTY(EditAnywhere, Category = "Sound", meta = (ClampMin = "0.1"))
	float PitchMultiplier = 1.f;
};
