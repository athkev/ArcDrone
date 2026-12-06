#include "BTTask_SetRandomTarget.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Vector.h"
#include "AIController.h"
#include "GameFramework/Actor.h"
#include "NavigationSystem.h"
#include "NavigationPath.h"
#include "DrawDebugHelpers.h"

UBTTask_SetRandomTarget::UBTTask_SetRandomTarget()
{
    NodeName = "Set Random Target";
    TargetKey.SelectedKeyName = TEXT("MoveTargetLocation");
    TargetKey.AddVectorFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_SetRandomTarget, TargetKey));
}

EBTNodeResult::Type UBTTask_SetRandomTarget::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
    UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
    AAIController* AI = OwnerComp.GetAIOwner();
    if (!BB || !AI || !AI->GetPawn()) return EBTNodeResult::Failed;

    FVector Origin = AI->GetPawn()->GetActorLocation();
    
    UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
    if (!NavSys) return EBTNodeResult::Failed;

    FVector ChosenTarget = FVector::ZeroVector;
    bool bFoundTarget = false;

    // Try finding a point that is explicitly far away (between 50% and 100% of the radius)
    for (int32 Attempt = 0; Attempt < 10; ++Attempt)
    {
        float R = FMath::RandRange(Radius * 0.5f, Radius);
        float Theta = FMath::RandRange(0.f, 2.f * PI);
        FVector SearchOrigin = Origin + FVector(FMath::Cos(Theta) * R, FMath::Sin(Theta) * R, 0.f);

        FNavLocation ProjectedLocation;
        if (NavSys->ProjectPointToNavigation(SearchOrigin, ProjectedLocation, FVector(500.f, 500.f, 500.f)))
        {
            UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(GetWorld(), Origin, ProjectedLocation.Location);
            if (Path && Path->PathPoints.Num() > 1 && Path->IsValid() && !Path->IsPartial() && FVector::Dist(Origin, ProjectedLocation.Location) > AcceptanceRadius * 1.5f)
            {
                ChosenTarget = ProjectedLocation.Location + FVector(0, 0, HoverHeight);
                bFoundTarget = true;
                break;
            }
        }
    }

    // Fallback if the drone is cornered
    if (!bFoundTarget)
    {
        FNavLocation RandomLoc;
        if (NavSys->GetRandomReachablePointInRadius(Origin, Radius, RandomLoc))
        {
            UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(GetWorld(), Origin, RandomLoc.Location);
            if (Path && Path->PathPoints.Num() > 1 && Path->IsValid() && !Path->IsPartial())
            {
                ChosenTarget = RandomLoc.Location + FVector(0, 0, HoverHeight);
                bFoundTarget = true;
            }
        }
    }

    if (!bFoundTarget) return EBTNodeResult::Failed;

    if (bDrawDebug)
    {
        DrawDebugSphere(GetWorld(), ChosenTarget, 60.f, 12, FColor::Green, false, 5.0f);
    }

    BB->SetValueAsVector(TargetKey.SelectedKeyName, ChosenTarget);
    return EBTNodeResult::Succeeded;
}