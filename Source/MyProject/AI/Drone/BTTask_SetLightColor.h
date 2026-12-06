#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_SetLightColor.generated.h"

/**
 * One-shot task: sets the drone behavior-state light color and volumetric scattering intensity.
 * Assign ADronePawn::BehaviorStateLight on the drone Blueprint (or call SetLight).
 * Place this node on each BT branch where you want a specific look.
 */
UCLASS()
class MYPROJECT_API UBTTask_SetLightColor : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_SetLightColor();

	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Light")
	FLinearColor LightColor = FLinearColor::White;

	/** Passed to ULightComponent::SetVolumetricScatteringIntensity. */
	UPROPERTY(EditAnywhere, Category = "Light", meta = (ClampMin = "0.0"))
	float VolumetricScatteringIntensity = 2.f;
};
