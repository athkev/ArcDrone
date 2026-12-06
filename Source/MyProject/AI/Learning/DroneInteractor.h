#pragma once
#include "CoreMinimal.h"
#include "LearningAgentsInteractor.h"
#include "DroneInteractor.generated.h"

/**
 * UDroneInteractor acts as the bridge between the UE5.4+ Learning Agents framework
 * and the specific Drone Pawn, defining what the drone sees and what it can do.
 */
UCLASS(BlueprintType, Blueprintable)
class MYPROJECT_API UDroneInteractor : public ULearningAgentsInteractor
{
    GENERATED_BODY()

public:

    // ---------------------------------------------------
    // Core Learning Agents Overrides
    // ---------------------------------------------------
    
    virtual void SpecifyAgentObservation_Implementation(FLearningAgentsObservationSchemaElement& OutObservationSchemaElement, ULearningAgentsObservationSchema* InObservationSchema) override;
    virtual void GatherAgentObservation_Implementation(FLearningAgentsObservationObjectElement& OutObservationObjectElement, ULearningAgentsObservationObject* InObservationObject, const int32 AgentId) override;

    virtual void SpecifyAgentAction_Implementation(FLearningAgentsActionSchemaElement& OutActionSchemaElement, ULearningAgentsActionSchema* InActionSchema) override;
    virtual void PerformAgentAction_Implementation(const ULearningAgentsActionObject* InActionObject, const FLearningAgentsActionObjectElement& InActionObjectElement, const int32 AgentId) override;

};
