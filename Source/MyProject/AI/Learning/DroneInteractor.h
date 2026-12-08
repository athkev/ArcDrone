#pragma once

#include "CoreMinimal.h"
#include "LearningAgentsInteractor.h"
#include "MyProject/AI/Drone/DroneControlContract.h"
#include "DroneInteractor.generated.h"

/**
 * UDroneInteractor acts as the bridge between UE5 Learning Agents and ADronePawn.
 * Uses Schema v3 (55-float physics-body-frame observations, 12-float explicit hover-trim residual or direct actions:
 * 4 throttles + 4 yaw/lateral gimbals + 4 pitch gimbals).
 */
UCLASS(BlueprintType, Blueprintable)
class MYPROJECT_API UDroneInteractor : public ULearningAgentsInteractor
{
	GENERATED_BODY()

public:
	UDroneInteractor();

	virtual void SpecifyAgentObservation_Implementation(FLearningAgentsObservationSchemaElement& OutObservationSchemaElement, ULearningAgentsObservationSchema* InObservationSchema) override;
	virtual void GatherAgentObservation_Implementation(FLearningAgentsObservationObjectElement& OutObservationObjectElement, ULearningAgentsObservationObject* InObservationObject, const int32 AgentId) override;

	virtual void SpecifyAgentAction_Implementation(FLearningAgentsActionSchemaElement& OutActionSchemaElement, ULearningAgentsActionSchema* InActionSchema) override;
	virtual void PerformAgentAction_Implementation(const ULearningAgentsActionObject* InActionObject, const FLearningAgentsActionObjectElement& InActionObjectElement, const int32 AgentId) override;

	/** Enable recording of raw pre-clamp policy output statistics (min/max/mean/clamp/NaN). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Diagnostics")
	bool bRecordRawActionDiagnostics = true;

	/** Resets accumulated raw action diagnostics and non-finite/clamp counters. */
	void ResetDiagnostics();

	/** Formats a concise summary of raw policy output distributions across all 12 channels. */
	FString GetRawActionDiagnosticsSummary() const;

	int64 GetTotalNonFiniteObservationCount() const { return TotalNonFiniteObsCount; }
	int64 GetTotalClampedObservationCount() const { return TotalClampedObsCount; }

private:
	TArray<FDroneActionChannelStats> RawChannelStats;
	int64 TotalNonFiniteObsCount = 0;
	int64 TotalClampedObsCount = 0;
	bool bLoggedInvalidSlotLayout = false;
};
