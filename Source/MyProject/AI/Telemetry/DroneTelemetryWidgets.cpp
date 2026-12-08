#include "DroneTelemetryWidgets.h"
#include "DroneTelemetrySamplerComponent.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "Blueprint/WidgetTree.h"
#include "Components/Border.h"
#include "Components/Button.h"
#include "Components/HorizontalBox.h"
#include "Components/HorizontalBoxSlot.h"
#include "Components/SizeBox.h"
#include "Components/Spacer.h"
#include "Components/TextBlock.h"
#include "Components/VerticalBox.h"
#include "Components/VerticalBoxSlot.h"
#include "Engine/World.h"
#include "Fonts/SlateFontInfo.h"
#include "Framework/Application/SlateApplication.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "TimerManager.h"
#include "Widgets/SLeafWidget.h"

// ============================================================================
// Slate Leaf: Drone Schematic
// ============================================================================
class SDroneSchematicLeaf : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SDroneSchematicLeaf) {}
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs) {}

	void UpdateData(const FDroneTelemetrySnapshot& InSnap, bool bInSideView, bool bInShowSensors, float InViewExtentCm)
	{
		Snapshot = InSnap;
		bSideView = bInSideView;
		bShowSensors = bInShowSensors;
		ViewHalfExtentCm = FMath::Max(InViewExtentCm, 100.f);
	}

	virtual FVector2D ComputeDesiredSize(float) const override
	{
		return FVector2D(360.f, 320.f);
	}

	virtual int32 OnPaint(
		const FPaintArgs& Args,
		const FGeometry& AllottedGeometry,
		const FSlateRect& MyCullingRect,
		FSlateWindowElementList& OutDrawElements,
		int32 LayerId,
		const FWidgetStyle& InWidgetStyle,
		bool bParentEnabled) const override
	{
		const FVector2D Size = AllottedGeometry.GetLocalSize();
		const FVector2D Center = Size * 0.5f;
		const float MinDim = FMath::Min(Size.X, Size.Y);
		const float CmToPx = (MinDim * 0.42f) / FMath::Max(ViewHalfExtentCm, 50.f);

		auto ProjectLocal = [this, Center, CmToPx](const FVector& LocalPos) -> FVector2D
		{
			if (!bSideView)
			{
				// Top-down: +X forward (Up on screen), +Y right (Right on screen)
				return FVector2D(Center.X + LocalPos.Y * CmToPx, Center.Y - LocalPos.X * CmToPx);
			}
			// Side view: +X forward (Right on screen), +Z up (Up on screen)
			return FVector2D(Center.X + LocalPos.X * CmToPx, Center.Y - LocalPos.Z * CmToPx);
		};

		auto ProjectDir2D = [this](const FVector& LocalDir) -> FVector2D
		{
			if (!bSideView)
			{
				return FVector2D(LocalDir.Y, -LocalDir.X);
			}
			return FVector2D(LocalDir.X, -LocalDir.Z);
		};

		const FSlateBrush* WhiteBrush = FCoreStyle::Get().GetBrush(TEXT("GenericWhiteBox"));
		const FSlateFontInfo SmallFont = FCoreStyle::GetDefaultFontStyle("Regular", 8);
		const FSlateFontInfo BoldFont = FCoreStyle::GetDefaultFontStyle("Bold", 9);

		// Background panel
		FSlateDrawElement::MakeBox(
			OutDrawElements, LayerId++,
			AllottedGeometry.ToPaintGeometry(),
			WhiteBrush, ESlateDrawEffect::None, FLinearColor(0.05f, 0.07f, 0.10f, 0.92f));

		// Collision envelope outline (circle or box extent)
		{
			const float EnvR = Snapshot.EnvelopeRadiusCm;
			TArray<FVector2D> CirclePts;
			constexpr int32 Segs = 32;
			CirclePts.Reserve(Segs + 1);
			for (int32 i = 0; i <= Segs; ++i)
			{
				const float Ang = (static_cast<float>(i) / Segs) * 2.f * PI;
				const FVector P = bSideView
					? FVector(FMath::Cos(Ang) * EnvR, 0.f, FMath::Sin(Ang) * EnvR)
					: FVector(FMath::Cos(Ang) * EnvR, FMath::Sin(Ang) * EnvR, 0.f);
				CirclePts.Add(ProjectLocal(P));
			}
			FSlateDrawElement::MakeLines(OutDrawElements, LayerId++, AllottedGeometry.ToPaintGeometry(),
				CirclePts, ESlateDrawEffect::None, FLinearColor(0.25f, 0.45f, 0.65f, 0.35f), true, 1.0f);

			// Hull physics box extent
			const FVector Ext = Snapshot.EnvelopeExtentsCm;
			TArray<FVector2D> BoxPts;
			if (!bSideView)
			{
				BoxPts = {
					ProjectLocal(FVector( Ext.X, -Ext.Y, 0.f)),
					ProjectLocal(FVector( Ext.X,  Ext.Y, 0.f)),
					ProjectLocal(FVector(-Ext.X,  Ext.Y, 0.f)),
					ProjectLocal(FVector(-Ext.X, -Ext.Y, 0.f)),
					ProjectLocal(FVector( Ext.X, -Ext.Y, 0.f))
				};
			}
			else
			{
				BoxPts = {
					ProjectLocal(FVector( Ext.X, 0.f,  Ext.Z)),
					ProjectLocal(FVector( Ext.X, 0.f, -Ext.Z)),
					ProjectLocal(FVector(-Ext.X, 0.f, -Ext.Z)),
					ProjectLocal(FVector(-Ext.X, 0.f,  Ext.Z)),
					ProjectLocal(FVector( Ext.X, 0.f,  Ext.Z))
				};
			}
			FSlateDrawElement::MakeLines(OutDrawElements, LayerId++, AllottedGeometry.ToPaintGeometry(),
				BoxPts, ESlateDrawEffect::None, FLinearColor(0.55f, 0.70f, 0.85f, 0.7f), true, 1.5f);
		}

		auto MakeLinePair = [&](const FVector2D& A, const FVector2D& B, const FLinearColor& Col, float Thick)
		{
			TArray<FVector2D> Pts;
			Pts.Add(A);
			Pts.Add(B);
			FSlateDrawElement::MakeLines(OutDrawElements, LayerId++, AllottedGeometry.ToPaintGeometry(),
				Pts, ESlateDrawEffect::None, Col, true, Thick);
		};

		// Body axes (+X forward = Red, +Y/+Z = Green/Blue)
		{
			const FVector2D OriginPx = ProjectLocal(FVector::ZeroVector);
			const FVector2D FwdEnd = ProjectLocal(FVector(80.f, 0.f, 0.f));
			MakeLinePair(OriginPx, FwdEnd, FLinearColor(0.95f, 0.30f, 0.30f, 0.9f), 2.0f);

			const FVector SecondAxis = bSideView ? FVector(0.f, 0.f, 60.f) : FVector(0.f, 80.f, 0.f);
			const FLinearColor SecondColor = bSideView ? FLinearColor(0.30f, 0.60f, 1.0f, 0.9f) : FLinearColor(0.30f, 0.90f, 0.40f, 0.9f);
			MakeLinePair(OriginPx, ProjectLocal(SecondAxis), SecondColor, 2.0f);
		}

		// COM marker (crosshair)
		{
			const FVector2D ComPx = ProjectLocal(Snapshot.HullCOMLocalCm);
			MakeLinePair(ComPx + FVector2D(-6.f, 0.f), ComPx + FVector2D(6.f, 0.f), FLinearColor::Yellow, 1.5f);
			MakeLinePair(ComPx + FVector2D(0.f, -6.f), ComPx + FVector2D(0.f, 6.f), FLinearColor::Yellow, 1.5f);
			FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
				AllottedGeometry.ToPaintGeometry(FVector2D(60.f, 14.f), FSlateLayoutTransform(ComPx + FVector2D(6.f, -6.f))),
				TEXT("COM"), SmallFont, ESlateDrawEffect::None, FLinearColor::Yellow);
		}

		// Optional 16 sensor rays
		if (bShowSensors)
		{
			for (const FDroneSensorRaySample& Ray : Snapshot.SensorRays)
			{
				const float DrawDist = FMath::Min(Ray.HitDistanceCm, ViewHalfExtentCm);
				const FVector2D P0 = ProjectLocal(FVector::ZeroVector);
				const FVector2D P1 = ProjectLocal(Ray.LocalDirection * DrawDist);
				const FLinearColor RayCol = Ray.bHit
					? FLinearColor::LerpUsingHSV(FLinearColor::Yellow, FLinearColor::Red, Ray.NormalizedDensity)
					: FLinearColor(0.20f, 0.70f, 0.35f, 0.20f);
				MakeLinePair(P0, P1, RayCol, Ray.bHit ? 1.5f : 1.0f);
			}
		}

		// Target & Desired Heading arrows
		{
			const FVector2D OriginPx = ProjectLocal(FVector::ZeroVector);
			const FVector2D TargetVec = ProjectDir2D(Snapshot.TargetLocalDir).GetSafeNormal() * 95.f;
			MakeLinePair(OriginPx, OriginPx + TargetVec, FLinearColor(0.20f, 1.0f, 0.45f, 0.95f), 2.5f);

			const FVector2D HeadingVec = ProjectDir2D(Snapshot.DesiredHeadingLocalDir).GetSafeNormal() * 75.f;
			MakeLinePair(OriginPx, OriginPx + HeadingVec, FLinearColor(0.20f, 0.85f, 1.0f, 0.90f), 2.0f);
		}

		// Four Fixed Thruster Slots
		const FVector2D OriginPx = ProjectLocal(FVector::ZeroVector);
		for (const FDroneThrusterSlotSnapshot& Slot : Snapshot.Thrusters)
		{
			const FVector2D PivotPx = ProjectLocal(Slot.PivotLocalPosCm);
			const FVector2D ForceCenterPx = ProjectLocal(Slot.ForceApplicationLocalPosCm);

			// Arm line from hull center to hinge pivot
			MakeLinePair(OriginPx, PivotPx, FLinearColor(0.45f, 0.50f, 0.55f, 0.8f), 2.0f);

			FLinearColor StatusCol = FLinearColor(0.2f, 0.9f, 0.4f, 1.f);
			FString StatusTag = TEXT("OK");
			if (Slot.Status == EDroneSlotOperationalStatus::Degraded)
			{
				StatusCol = FLinearColor(1.0f, 0.75f, 0.15f, 1.f);
				StatusTag = TEXT("DEG");
			}
			else if (Slot.Status == EDroneSlotOperationalStatus::Detached)
			{
				StatusCol = FLinearColor(1.0f, 0.25f, 0.25f, 1.f);
				StatusTag = TEXT("DET");
			}
			else if (Slot.Status == EDroneSlotOperationalStatus::MissingConfigError)
			{
				StatusCol = FLinearColor(0.9f, 0.2f, 0.9f, 1.f);
				StatusTag = TEXT("ERR");
			}

			// Status marker shape (box or X for detached)
			if (Slot.Status == EDroneSlotOperationalStatus::Detached)
			{
				MakeLinePair(PivotPx + FVector2D(-7.f, -7.f), PivotPx + FVector2D(7.f, 7.f), StatusCol, 2.5f);
				MakeLinePair(PivotPx + FVector2D(-7.f, 7.f), PivotPx + FVector2D(7.f, -7.f), StatusCol, 2.5f);

				// Detached debris marker at its live relative offset (clamped inside canvas)
				const FVector2D DebrisPx = ProjectLocal(Slot.DebrisLocalPosCm);
				const FVector2D ClampedDebris(FMath::Clamp(DebrisPx.X, 16.f, Size.X - 16.f), FMath::Clamp(DebrisPx.Y, 16.f, Size.Y - 16.f));
				FSlateDrawElement::MakeBox(
					OutDrawElements, LayerId++,
					AllottedGeometry.ToPaintGeometry(FVector2D(8.f, 8.f), FSlateLayoutTransform(ClampedDebris - FVector2D(4.f, 4.f))),
					WhiteBrush, ESlateDrawEffect::None, FLinearColor(1.f, 0.45f, 0.15f, 0.9f));
				FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
					AllottedGeometry.ToPaintGeometry(FVector2D(90.f, 14.f), FSlateLayoutTransform(ClampedDebris + FVector2D(6.f, -6.f))),
					FString::Printf(TEXT("%s DEBRIS"), *Slot.SlotShortName.ToString()), SmallFont, ESlateDrawEffect::None, FLinearColor(1.f, 0.55f, 0.2f, 1.f));
			}
			else
			{
				// Hinge pivot marker
				FSlateDrawElement::MakeBox(
					OutDrawElements, LayerId++,
					AllottedGeometry.ToPaintGeometry(FVector2D(7.f, 7.f), FSlateLayoutTransform(PivotPx - FVector2D(3.5f, 3.5f))),
					WhiteBrush, ESlateDrawEffect::None, FLinearColor(0.2f, 0.9f, 1.f, 0.9f));

				// Strut from hinge pivot to thruster circle center
				MakeLinePair(PivotPx, ForceCenterPx, FLinearColor(0.75f, 0.80f, 0.85f, 0.85f), 1.5f);

				// Force origin marker at center of thruster circle
				FSlateDrawElement::MakeBox(
					OutDrawElements, LayerId++,
					AllottedGeometry.ToPaintGeometry(FVector2D(11.f, 11.f), FSlateLayoutTransform(ForceCenterPx - FVector2D(5.5f, 5.5f))),
					WhiteBrush, ESlateDrawEffect::None, StatusCol);

				// Commanded thrust direction (cyan) from thruster circle center
				const FVector2D CmdVec = ProjectDir2D(Slot.BaseThrustDirLocal) * (20.f + Slot.CommandedThrottle * 45.f);
				MakeLinePair(ForceCenterPx, ForceCenterPx + CmdVec, FLinearColor(0.2f, 0.85f, 1.f, 0.55f), 1.5f);

				// Actual applied thrust vector (gold) from thruster circle center
				const FVector2D ActVec = ProjectDir2D(Slot.CurrentThrustDirLocal) * (20.f + Slot.AppliedThrottle * 50.f);
				MakeLinePair(ForceCenterPx, ForceCenterPx + ActVec, FLinearColor(1.f, 0.9f, 0.2f, 0.95f), 2.5f);
			}

			// Numeric label
			const FString Label = FString::Printf(TEXT("%s[%s] %.0f%% Y%+.1f P%+.1f HP%.0f%%"),
				*Slot.SlotShortName.ToString(),
				*StatusTag,
				Slot.AppliedThrottle * 100.f,
				Slot.ActualGimbalDeg,
				Slot.ActualPitchGimbalDeg,
				Slot.HealthFraction * 100.f);
			FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
				AllottedGeometry.ToPaintGeometry(FVector2D(190.f, 16.f), FSlateLayoutTransform(ForceCenterPx + FVector2D(8.f, -14.f))),
				Label, SmallFont, ESlateDrawEffect::None, FLinearColor::White);
		}

		// Legend & View header
		const FString Legend = FString::Printf(
			TEXT("%s (+/-%.0f cm) | Red:+X Fwd | Yel:COM | Grn:Target | Cyn:Head/Cmd | Gld:AppliedThrust"),
			bSideView ? TEXT("SIDE XZ") : TEXT("TOP XY"), ViewHalfExtentCm);
		FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
			AllottedGeometry.ToPaintGeometry(FVector2D(Size.X - 12.f, 16.f), FSlateLayoutTransform(FVector2D(6.f, 4.f))),
			Legend, SmallFont, ESlateDrawEffect::None, FLinearColor(0.8f, 0.85f, 0.9f, 1.f));

		const FString MassFooter = FString::Printf(
			TEXT("HullMass: %.2f kg | Assemblies: %.2f kg | CoupledTotal: %.2f kg"),
			Snapshot.HullMassKg, Snapshot.ConnectedAssembliesMassKg, Snapshot.CoupledTotalMassKg);
		FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
			AllottedGeometry.ToPaintGeometry(FVector2D(Size.X - 12.f, 16.f), FSlateLayoutTransform(FVector2D(6.f, Size.Y - 18.f))),
			MassFooter, BoldFont, ESlateDrawEffect::None, FLinearColor(0.9f, 0.9f, 0.9f, 1.f));

		return LayerId;
	}

private:
	FDroneTelemetrySnapshot Snapshot;
	bool bSideView = false;
	bool bShowSensors = true;
	float ViewHalfExtentCm = 280.f;
};

// ============================================================================
// Slate Leaf: Time-Series Graph
// ============================================================================
class SDroneGraphLeaf : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SDroneGraphLeaf) {}
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs) {}

	void UpdateData(
		const FString& InTitle,
		const FString& InUnitLabel,
		float InTimeWindowSec,
		bool bInAutoRange,
		float InFixedMinY,
		float InFixedMaxY,
		const TArray<FDroneGraphSeries>& InSeries,
		const TArray<double>& InEvents)
	{
		Title = InTitle;
		UnitLabel = InUnitLabel;
		TimeWindowSec = FMath::Max(InTimeWindowSec, 1.f);
		bAutoRange = bInAutoRange;
		FixedMinY = InFixedMinY;
		FixedMaxY = InFixedMaxY;
		Series = InSeries;
		EventMarkers = InEvents;
	}

	virtual FVector2D ComputeDesiredSize(float) const override
	{
		return FVector2D(380.f, 110.f);
	}

	virtual int32 OnPaint(
		const FPaintArgs& Args,
		const FGeometry& AllottedGeometry,
		const FSlateRect& MyCullingRect,
		FSlateWindowElementList& OutDrawElements,
		int32 LayerId,
		const FWidgetStyle& InWidgetStyle,
		bool bParentEnabled) const override
	{
		const FVector2D Size = AllottedGeometry.GetLocalSize();
		const FSlateBrush* WhiteBrush = FCoreStyle::Get().GetBrush(TEXT("GenericWhiteBox"));
		const FSlateFontInfo SmallFont = FCoreStyle::GetDefaultFontStyle("Regular", 8);

		FSlateDrawElement::MakeBox(
			OutDrawElements, LayerId++,
			AllottedGeometry.ToPaintGeometry(),
			WhiteBrush, ESlateDrawEffect::None, FLinearColor(0.06f, 0.08f, 0.11f, 0.90f));

		const float PadL = 46.f, PadR = 8.f, PadT = 18.f, PadB = 14.f;
		const float PlotW = FMath::Max(Size.X - PadL - PadR, 20.f);
		const float PlotH = FMath::Max(Size.Y - PadT - PadB, 20.f);

		float MinY = FixedMinY;
		float MaxY = FixedMaxY;
		double MaxT = 0.0;
		bool bHasPoints = false;

		for (const FDroneGraphSeries& S : Series)
		{
			for (const FVector2D& Pt : S.Points)
			{
				MaxT = FMath::Max(MaxT, static_cast<double>(Pt.X));
				if (bAutoRange)
				{
					if (!bHasPoints)
					{
						MinY = Pt.Y;
						MaxY = Pt.Y;
					}
					else
					{
						MinY = FMath::Min(MinY, Pt.Y);
						MaxY = FMath::Max(MaxY, Pt.Y);
					}
				}
				bHasPoints = true;
			}
		}

		if (bAutoRange)
		{
			if (!bHasPoints)
			{
				MinY = 0.f;
				MaxY = 1.f;
			}
			else if (FMath::Abs(MaxY - MinY) < 0.01f)
			{
				MinY -= 1.f;
				MaxY += 1.f;
			}
			else
			{
				const float Pad = (MaxY - MinY) * 0.1f;
				MinY -= Pad;
				MaxY += Pad;
			}
		}

		const double MinT = MaxT - static_cast<double>(TimeWindowSec);

		// Axes box
		{
			TArray<FVector2D> AxisPts = {
				FVector2D(PadL, PadT),
				FVector2D(PadL, PadT + PlotH),
				FVector2D(PadL + PlotW, PadT + PlotH)
			};
			FSlateDrawElement::MakeLines(OutDrawElements, LayerId++, AllottedGeometry.ToPaintGeometry(),
				AxisPts, ESlateDrawEffect::None, FLinearColor(0.35f, 0.40f, 0.48f, 0.8f), true, 1.0f);
		}

		// Event markers
		for (double EvT : EventMarkers)
		{
			if (EvT >= MinT && EvT <= MaxT)
			{
				const float AlphaX = static_cast<float>((EvT - MinT) / FMath::Max(static_cast<double>(TimeWindowSec), 0.1));
				const float Px = PadL + AlphaX * PlotW;
				TArray<FVector2D> MarkerPts = { FVector2D(Px, PadT), FVector2D(Px, PadT + PlotH) };
				FSlateDrawElement::MakeLines(OutDrawElements, LayerId++, AllottedGeometry.ToPaintGeometry(),
					MarkerPts, ESlateDrawEffect::None, FLinearColor(1.f, 0.3f, 0.3f, 0.7f), true, 1.5f);
			}
		}

		// Plot series
		for (const FDroneGraphSeries& S : Series)
		{
			if (S.Points.Num() < 2)
			{
				continue;
			}
			TArray<FVector2D> LinePts;
			LinePts.Reserve(S.Points.Num());
			for (const FVector2D& Pt : S.Points)
			{
				const float AlphaX = FMath::Clamp(static_cast<float>((static_cast<double>(Pt.X) - MinT) / static_cast<double>(TimeWindowSec)), 0.f, 1.f);
				const float AlphaY = FMath::Clamp((Pt.Y - MinY) / FMath::Max(MaxY - MinY, KINDA_SMALL_NUMBER), 0.f, 1.f);
				LinePts.Add(FVector2D(PadL + AlphaX * PlotW, PadT + PlotH - AlphaY * PlotH));
			}
			FSlateDrawElement::MakeLines(OutDrawElements, LayerId++, AllottedGeometry.ToPaintGeometry(),
				LinePts, ESlateDrawEffect::None, S.Color, true, 1.6f);
		}

		// Labels
		const FString HeaderStr = FString::Printf(TEXT("%s (%s)"), *Title, *UnitLabel);
		FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
			AllottedGeometry.ToPaintGeometry(FVector2D(Size.X - 10.f, 14.f), FSlateLayoutTransform(FVector2D(PadL, 2.f))),
			HeaderStr, SmallFont, ESlateDrawEffect::None, FLinearColor(0.9f, 0.92f, 0.95f, 1.f));

		FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
			AllottedGeometry.ToPaintGeometry(FVector2D(44.f, 12.f), FSlateLayoutTransform(FVector2D(2.f, PadT - 4.f))),
			FString::Printf(TEXT("%.1f"), MaxY), SmallFont, ESlateDrawEffect::None, FLinearColor(0.75f, 0.8f, 0.85f, 1.f));
		FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
			AllottedGeometry.ToPaintGeometry(FVector2D(44.f, 12.f), FSlateLayoutTransform(FVector2D(2.f, PadT + PlotH - 10.f))),
			FString::Printf(TEXT("%.1f"), MinY), SmallFont, ESlateDrawEffect::None, FLinearColor(0.75f, 0.8f, 0.85f, 1.f));

		// Compact legend on top right
		float LegendX = Size.X - 8.f;
		for (int32 i = Series.Num() - 1; i >= 0; --i)
		{
			LegendX -= 46.f;
			if (LegendX < PadL + 120.f) break;
			FSlateDrawElement::MakeText(OutDrawElements, LayerId++,
				AllottedGeometry.ToPaintGeometry(FVector2D(44.f, 12.f), FSlateLayoutTransform(FVector2D(LegendX, 2.f))),
				Series[i].Label, SmallFont, ESlateDrawEffect::None, Series[i].Color);
		}

		return LayerId;
	}

private:
	FString Title;
	FString UnitLabel;
	float TimeWindowSec = 30.f;
	bool bAutoRange = true;
	float FixedMinY = -1.f;
	float FixedMaxY = 1.f;
	TArray<FDroneGraphSeries> Series;
	TArray<double> EventMarkers;
};

// ============================================================================
// UDroneSchematicWidget
// ============================================================================
TSharedRef<SWidget> UDroneSchematicWidget::RebuildWidget()
{
	SlateSchematic = SNew(SDroneSchematicLeaf);
	SlateSchematic->UpdateData(CachedSnapshot, bSideView, bShowSensorRays, ViewHalfExtentCm);
	return SlateSchematic.ToSharedRef();
}

void UDroneSchematicWidget::ReleaseSlateResources(bool bReleaseChildren)
{
	Super::ReleaseSlateResources(bReleaseChildren);
	SlateSchematic.Reset();
}

void UDroneSchematicWidget::SetSnapshot(const FDroneTelemetrySnapshot& InSnapshot)
{
	CachedSnapshot = InSnapshot;
	if (SlateSchematic.IsValid())
	{
		SlateSchematic->UpdateData(CachedSnapshot, bSideView, bShowSensorRays, ViewHalfExtentCm);
	}
}

void UDroneSchematicWidget::SetSideView(bool bInSideView)
{
	bSideView = bInSideView;
	if (SlateSchematic.IsValid())
	{
		SlateSchematic->UpdateData(CachedSnapshot, bSideView, bShowSensorRays, ViewHalfExtentCm);
	}
}

void UDroneSchematicWidget::SetShowSensorRays(bool bInShow)
{
	bShowSensorRays = bInShow;
	if (SlateSchematic.IsValid())
	{
		SlateSchematic->UpdateData(CachedSnapshot, bSideView, bShowSensorRays, ViewHalfExtentCm);
	}
}

void UDroneSchematicWidget::SetViewHalfExtentCm(float InExtentCm)
{
	ViewHalfExtentCm = FMath::Max(InExtentCm, 100.f);
	if (SlateSchematic.IsValid())
	{
		SlateSchematic->UpdateData(CachedSnapshot, bSideView, bShowSensorRays, ViewHalfExtentCm);
	}
}

// ============================================================================
// UDroneTimeSeriesGraphWidget
// ============================================================================
TSharedRef<SWidget> UDroneTimeSeriesGraphWidget::RebuildWidget()
{
	SlateGraph = SNew(SDroneGraphLeaf);
	SlateGraph->UpdateData(Title, UnitLabel, TimeWindowSec, bAutoRange, FixedMinY, FixedMaxY, Series, EventMarkersSec);
	return SlateGraph.ToSharedRef();
}

void UDroneTimeSeriesGraphWidget::ReleaseSlateResources(bool bReleaseChildren)
{
	Super::ReleaseSlateResources(bReleaseChildren);
	SlateGraph.Reset();
}

void UDroneTimeSeriesGraphWidget::ConfigureGraph(const FString& InTitle, const FString& InUnitLabel, float InTimeWindowSec, bool bInAutoRange, float InMinY, float InMaxY)
{
	Title = InTitle;
	UnitLabel = InUnitLabel;
	TimeWindowSec = InTimeWindowSec;
	bAutoRange = bInAutoRange;
	FixedMinY = InMinY;
	FixedMaxY = InMaxY;
	if (SlateGraph.IsValid())
	{
		SlateGraph->UpdateData(Title, UnitLabel, TimeWindowSec, bAutoRange, FixedMinY, FixedMaxY, Series, EventMarkersSec);
	}
}

void UDroneTimeSeriesGraphWidget::SetSeriesData(const TArray<FDroneGraphSeries>& InSeries, const TArray<double>& InEventMarkerTimesSec)
{
	Series = InSeries;
	EventMarkersSec = InEventMarkerTimesSec;
	if (SlateGraph.IsValid())
	{
		SlateGraph->UpdateData(Title, UnitLabel, TimeWindowSec, bAutoRange, FixedMinY, FixedMaxY, Series, EventMarkersSec);
	}
}

// ============================================================================
// UDroneTelemetryDashboardWidget
// ============================================================================
TSharedRef<SWidget> UDroneTelemetryDashboardWidget::RebuildWidget()
{
	if (WidgetTree && WidgetTree->RootWidget == nullptr)
	{
		UBorder* RootBorder = WidgetTree->ConstructWidget<UBorder>(UBorder::StaticClass(), TEXT("DashboardRootBorder"));
		RootBorder->SetBrushColor(FLinearColor(0.02f, 0.03f, 0.05f, 0.82f));
		RootBorder->SetPadding(FMargin(8.f));
		WidgetTree->RootWidget = RootBorder;

		UVerticalBox* MainCol = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass(), TEXT("MainCol"));
		RootBorder->SetContent(MainCol);

		// --- Top Toolbar ---
		UHorizontalBox* Toolbar = WidgetTree->ConstructWidget<UHorizontalBox>(UHorizontalBox::StaticClass(), TEXT("Toolbar"));
		MainCol->AddChildToVerticalBox(Toolbar);

		HeaderSummaryText = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass(), TEXT("HeaderSummary"));
		HeaderSummaryText->SetText(FText::FromString(TEXT("ArcDrone Telemetry Dashboard")));
		UHorizontalBoxSlot* HeaderSlot = Toolbar->AddChildToHorizontalBox(HeaderSummaryText);
		HeaderSlot->SetSize(FSlateChildSize(ESlateSizeRule::Fill));

		auto MakeToolBtn = [this, Toolbar](const TCHAR* Name, const TCHAR* InitialLabel, UTextBlock*& OutTxt) -> UButton*
		{
			UButton* Btn = WidgetTree->ConstructWidget<UButton>(UButton::StaticClass(), Name);
			OutTxt = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass());
			OutTxt->SetText(FText::FromString(InitialLabel));
			Btn->SetContent(OutTxt);
			Toolbar->AddChildToHorizontalBox(Btn);
			return Btn;
		};

		if (UButton* B = MakeToolBtn(TEXT("BtnMode"), TEXT("Mode:Demo"), ModeButtonText)) B->OnClicked.AddUniqueDynamic(this, &UDroneTelemetryDashboardWidget::OnClickedToggleMode);
		if (UButton* B = MakeToolBtn(TEXT("BtnView"), TEXT("View:Top"), ViewButtonText)) B->OnClicked.AddUniqueDynamic(this, &UDroneTelemetryDashboardWidget::OnClickedToggleView);
		if (UButton* B = MakeToolBtn(TEXT("BtnWin"), TEXT("Win:30s"), WindowButtonText)) B->OnClicked.AddUniqueDynamic(this, &UDroneTelemetryDashboardWidget::OnClickedCycleWindow);
		if (UButton* B = MakeToolBtn(TEXT("BtnPause"), TEXT("Pause"), PauseButtonText)) B->OnClicked.AddUniqueDynamic(this, &UDroneTelemetryDashboardWidget::OnClickedPause);
		{
			UTextBlock* ClearTxt = nullptr;
			if (UButton* B = MakeToolBtn(TEXT("BtnClear"), TEXT("Clear"), ClearTxt)) B->OnClicked.AddUniqueDynamic(this, &UDroneTelemetryDashboardWidget::OnClickedClear);
		}
		if (UButton* B = MakeToolBtn(TEXT("BtnRec"), TEXT("Rec:OFF"), RecordButtonText)) B->OnClicked.AddUniqueDynamic(this, &UDroneTelemetryDashboardWidget::OnClickedRecord);
		{
			UTextBlock* HideTxt = nullptr;
			if (UButton* B = MakeToolBtn(TEXT("BtnHide"), TEXT("Hide"), HideTxt)) B->OnClicked.AddUniqueDynamic(this, &UDroneTelemetryDashboardWidget::OnClickedHide);
		}

		// --- Two-Column Body ---
		UHorizontalBox* BodyRow = WidgetTree->ConstructWidget<UHorizontalBox>(UHorizontalBox::StaticClass(), TEXT("BodyRow"));
		UVerticalBoxSlot* BodySlot = MainCol->AddChildToVerticalBox(BodyRow);
		BodySlot->SetSize(FSlateChildSize(ESlateSizeRule::Fill));

		// Left Column: Schematic + Motor Table + AI/BT Panel
		UVerticalBox* LeftCol = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass(), TEXT("LeftCol"));
		UHorizontalBoxSlot* LeftSlot = BodyRow->AddChildToHorizontalBox(LeftCol);
		LeftSlot->SetSize(FSlateChildSize(ESlateSizeRule::Fill));

		USizeBox* SchemBox = WidgetTree->ConstructWidget<USizeBox>(USizeBox::StaticClass(), TEXT("SchemBox"));
		SchemBox->SetHeightOverride(300.f);
		SchematicWidget = WidgetTree->ConstructWidget<UDroneSchematicWidget>(UDroneSchematicWidget::StaticClass(), TEXT("Schematic"));
		SchemBox->SetContent(SchematicWidget);
		LeftCol->AddChildToVerticalBox(SchemBox);

		// Motor Table Header + 4 fixed rows
		UTextBlock* TableHeader = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass(), TEXT("MotorHeader"));
		TableHeader->SetText(FText::FromString(TEXT("Slot | Status | HP% | Thr Cmd/App | Yaw Cmd/Deg | Pitch Cmd/Deg | Thrust")));
		LeftCol->AddChildToVerticalBox(TableHeader);

		MotorTableRows.Reset();
		for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
		{
			UTextBlock* Row = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass());
			Row->SetText(FText::FromString(TEXT("--")));
			LeftCol->AddChildToVerticalBox(Row);
			MotorTableRows.Add(Row);
		}

		AIBTPanelText = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass(), TEXT("AIBTPanel"));
		AIBTPanelText->SetAutoWrapText(true);
		LeftCol->AddChildToVerticalBox(AIBTPanelText);

		TrainingRecoveryText = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass(), TEXT("TrainingRecoveryPanel"));
		TrainingRecoveryText->SetAutoWrapText(true);
		LeftCol->AddChildToVerticalBox(TrainingRecoveryText);

		DeveloperDiagnosticsText = WidgetTree->ConstructWidget<UTextBlock>(UTextBlock::StaticClass(), TEXT("DevDiagPanel"));
		DeveloperDiagnosticsText->SetAutoWrapText(true);
		DeveloperDiagnosticsText->SetVisibility(ESlateVisibility::Collapsed);
		LeftCol->AddChildToVerticalBox(DeveloperDiagnosticsText);

		// Right Column: Live Flight & Training Graphs
		UVerticalBox* RightCol = WidgetTree->ConstructWidget<UVerticalBox>(UVerticalBox::StaticClass(), TEXT("RightCol"));
		UHorizontalBoxSlot* RightSlot = BodyRow->AddChildToHorizontalBox(RightCol);
		RightSlot->SetSize(FSlateChildSize(ESlateSizeRule::Fill));

		auto AddGraph = [this, RightCol](const TCHAR* Name, const FString& Title, const FString& Unit, bool bAuto, float MinY, float MaxY) -> UDroneTimeSeriesGraphWidget*
		{
			USizeBox* Box = WidgetTree->ConstructWidget<USizeBox>(USizeBox::StaticClass());
			Box->SetHeightOverride(90.f);
			UDroneTimeSeriesGraphWidget* G = WidgetTree->ConstructWidget<UDroneTimeSeriesGraphWidget>(UDroneTimeSeriesGraphWidget::StaticClass(), Name);
			G->ConfigureGraph(Title, Unit, ActiveTimeWindowSec, bAuto, MinY, MaxY);
			Box->SetContent(G);
			RightCol->AddChildToVerticalBox(Box);
			return G;
		};

		SpeedAndVelGraph = AddGraph(TEXT("G_Speed"), TEXT("Speed / Local Vel XYZ"), TEXT("cm/s"), true, -500.f, 500.f);
		AttitudeGraph = AddGraph(TEXT("G_Att"), TEXT("Attitude Roll/Pitch/Yaw"), TEXT("deg"), false, -90.f, 90.f);
		AngVelGraph = AddGraph(TEXT("G_AngVel"), TEXT("Local Angular Vel XYZ"), TEXT("deg/s"), true, -180.f, 180.f);
		ThrottleGraph = AddGraph(TEXT("G_Thr"), TEXT("Applied Throttles FL/FR/BL/BR"), TEXT("0..1"), false, 0.f, 1.f);
		GimbalGraph = AddGraph(TEXT("G_Gmb"), TEXT("Actual Yaw Gimbal Angles"), TEXT("deg"), false, -20.f, 20.f);
		PitchGimbalGraph = AddGraph(TEXT("G_PitchGmb"), TEXT("Actual Pitch Gimbal Angles"), TEXT("deg"), false, -20.f, 20.f);
		TrainingRewardGraph = AddGraph(TEXT("G_Rwd"), TEXT("StepReward / TargetDist(m)"), TEXT("val"), true, -10.f, 10.f);
	}

	return Super::RebuildWidget();
}

void UDroneTelemetryDashboardWidget::NativeConstruct()
{
	Super::NativeConstruct();
	if (UWorld* World = GetWorld())
	{
		World->GetTimerManager().SetTimer(
			RefreshTimerHandle,
			this,
			&UDroneTelemetryDashboardWidget::RefreshDashboardFromSampler,
			0.1f,
			true);
	}
}

void UDroneTelemetryDashboardWidget::NativeDestruct()
{
	if (UWorld* World = GetWorld())
	{
		World->GetTimerManager().ClearTimer(RefreshTimerHandle);
	}
	Super::NativeDestruct();
}

void UDroneTelemetryDashboardWidget::BindToDrone(ADronePawn* InDrone)
{
	TargetDrone = InDrone;
	if (InDrone)
	{
		UDroneTelemetrySamplerComponent* Sampler = InDrone->FindComponentByClass<UDroneTelemetrySamplerComponent>();
		if (!Sampler)
		{
			Sampler = NewObject<UDroneTelemetrySamplerComponent>(InDrone, TEXT("RuntimeTelemetrySampler"));
			Sampler->RegisterComponent();
		}
		BoundSampler = Sampler;
	}
}

void UDroneTelemetryDashboardWidget::SetDashboardVisible(bool bVisible)
{
	bDashboardShown = bVisible;
	SetVisibility(bVisible ? ESlateVisibility::Visible : ESlateVisibility::Collapsed);
}

void UDroneTelemetryDashboardWidget::ToggleDashboardVisibility()
{
	SetDashboardVisible(!bDashboardShown);
}

void UDroneTelemetryDashboardWidget::SetDeveloperMode(bool bEnableDev)
{
	bDeveloperMode = bEnableDev;
	if (ModeButtonText)
	{
		ModeButtonText->SetText(FText::FromString(bDeveloperMode ? TEXT("Mode:Dev") : TEXT("Mode:Demo")));
	}
	if (DeveloperDiagnosticsText)
	{
		DeveloperDiagnosticsText->SetVisibility(bDeveloperMode ? ESlateVisibility::Visible : ESlateVisibility::Collapsed);
	}
}

void UDroneTelemetryDashboardWidget::SetTimeWindowSeconds(float InWindowSec)
{
	ActiveTimeWindowSec = FMath::Clamp(InWindowSec, 5.f, 120.f);
	if (WindowButtonText)
	{
		WindowButtonText->SetText(FText::FromString(FString::Printf(TEXT("Win:%.0fs"), ActiveTimeWindowSec)));
	}
}

FString UDroneTelemetryDashboardWidget::FormatStatusBadge(EDroneSlotOperationalStatus Status) const
{
	switch (Status)
	{
	case EDroneSlotOperationalStatus::Healthy:            return TEXT("HEALTHY");
	case EDroneSlotOperationalStatus::Degraded:           return TEXT("DEGRADED");
	case EDroneSlotOperationalStatus::Detached:           return TEXT("DETACHED");
	default:                                              return TEXT("ERR");
	}
}

void UDroneTelemetryDashboardWidget::RefreshDashboardFromSampler()
{
	if (!bDashboardShown || !BoundSampler.IsValid())
	{
		return;
	}

	const FDroneTelemetrySnapshot* Latest = BoundSampler->GetLatestSnapshot();
	if (!Latest)
	{
		return;
	}

	if (HeaderSummaryText)
	{
		HeaderSummaryText->SetText(FText::FromString(FString::Printf(
			TEXT("%s | %s | Ep#%d t=%.1fs | Schema Obs v%d Act v%d | Profile:%s Mesh:%s"),
			*Latest->DroneName,
			*Latest->TrainingPhaseName,
			Latest->EpisodeIndex,
			Latest->EpisodeTimeSec,
			Latest->ObsSchemaVersion,
			Latest->ActSchemaVersion,
			*Latest->PhysicsProfileId,
			*Latest->VisualMeshAssetName)));
	}

	if (SchematicWidget)
	{
		SchematicWidget->SetSnapshot(*Latest);
	}

	for (int32 i = 0; i < MotorTableRows.Num() && i < Latest->Thrusters.Num(); ++i)
	{
		const FDroneThrusterSlotSnapshot& T = Latest->Thrusters[i];
		MotorTableRows[i]->SetText(FText::FromString(FString::Printf(
			TEXT("%s | %-8s | %3.0f%% | %.2f/%.2f | %+.2f/%+4.1fd | %+.2f/%+4.1fd | %.0f"),
			*T.SlotShortName.ToString(),
			*FormatStatusBadge(T.Status),
			T.HealthFraction * 100.f,
			T.CommandedThrottle,
			T.AppliedThrottle,
			T.CommandedGimbalAlpha,
			T.ActualGimbalDeg,
			T.CommandedPitchGimbalAlpha,
			T.ActualPitchGimbalDeg,
			T.AppliedThrust)));
	}

	if (AIBTPanelText)
	{
		AIBTPanelText->SetText(FText::FromString(FString::Printf(
			TEXT("AI/BT: Ctrl=%s Poss=%s Brain=%s BB=%s | Target=%s See=%s | Route=%s | GMReady=%s Reg=%s InfAge=%.2fs Forces=%s | SpdLim=%.0fcm/s"),
			*Latest->AIControllerName,
			Latest->bPossessed ? TEXT("Y") : TEXT("N"),
			Latest->bBrainRunning ? TEXT("RUN") : TEXT("STOP"),
			Latest->bBlackboardValid ? TEXT("OK") : TEXT("NO"),
			*Latest->BTTargetActorName,
			Latest->bBTCanSeeTarget ? TEXT("Y") : TEXT("N"),
			*Latest->NavRouteStatus,
			Latest->bGameplayManagerReady ? TEXT("Y") : TEXT("N"),
			Latest->bRegisteredForInference ? TEXT("Y") : TEXT("N"),
			Latest->LastInferenceAgeSec,
			Latest->bMovementApplyingForces ? TEXT("ON") : TEXT("OFF"),
			Latest->CommanderSpeedLimitCmS)));
	}

	if (TrainingRecoveryText)
	{
		TrainingRecoveryText->SetText(FText::FromString(FString::Printf(
			TEXT("Train/Recov: EpRwd=%.1f Mean=%.1f Succ=%.0f%% LastEnd=%s | Disturb=%s Recov=%s (%.2fs) HoverFeas=%s"),
			Latest->EpisodeReward,
			Latest->RollingMeanReward,
			Latest->RollingSuccessRate * 100.f,
			*Latest->LastTerminationReason,
			*Latest->ActiveDisturbanceType.ToString(),
			Latest->bRecoveredFromDisturbance ? TEXT("YES") : TEXT("NO"),
			Latest->RecoveryDurationSec,
			Latest->bHoverFeasible ? TEXT("YES") : TEXT("NO"))));
	}

	if (bDeveloperMode && DeveloperDiagnosticsText)
	{
		FString RawStr;
		for (int32 i = 0; i < Latest->RawPolicyActions.Num(); ++i)
		{
			RawStr += FString::Printf(TEXT("%.2f "), Latest->RawPolicyActions[i]);
		}
		DeveloperDiagnosticsText->SetText(FText::FromString(FString::Printf(
			TEXT("DEV: HoverTrim=%.3f ObsNaN=%d ObsClamp=%d RawPolicy=[%s]"),
			Latest->HoverTrimThrottle, Latest->NonFiniteObsCount, Latest->ClampedObsCount, *RawStr)));
	}

	UpdateGraphsFromBuffer(*Latest);
}

void UDroneTelemetryDashboardWidget::UpdateGraphsFromBuffer(const FDroneTelemetrySnapshot& Latest)
{
	if (!BoundSampler.IsValid())
	{
		return;
	}

	TArray<FDroneTelemetrySnapshot> Samples;
	BoundSampler->GetFrameBuffer().GetChronologicalWindow(ActiveTimeWindowSec, Samples);
	if (Samples.IsEmpty())
	{
		return;
	}

	TArray<double> EventTimes;
	for (const FDroneDisturbanceEventRecord& Ev : BoundSampler->GetDisturbanceEvents())
	{
		EventTimes.Add(Ev.TimestampSec);
	}

	// Build series
	TArray<FDroneGraphSeries> SpeedS, AttS, AngS, ThrS, GmbS, PitchGmbS, RwdS;
	SpeedS.SetNum(4);
	SpeedS[0].Label = TEXT("Spd"); SpeedS[0].Color = FLinearColor::White;
	SpeedS[1].Label = TEXT("Vx");  SpeedS[1].Color = FLinearColor::Red;
	SpeedS[2].Label = TEXT("Vy");  SpeedS[2].Color = FLinearColor::Green;
	SpeedS[3].Label = TEXT("Vz");  SpeedS[3].Color = FLinearColor::Blue;

	AttS.SetNum(3);
	AttS[0].Label = TEXT("Roll");  AttS[0].Color = FLinearColor::Red;
	AttS[1].Label = TEXT("Pitch"); AttS[1].Color = FLinearColor::Green;
	AttS[2].Label = TEXT("Yaw");   AttS[2].Color = FLinearColor(0.3f, 0.7f, 1.f, 1.f);

	AngS.SetNum(3);
	AngS[0].Label = TEXT("Wx"); AngS[0].Color = FLinearColor::Red;
	AngS[1].Label = TEXT("Wy"); AngS[1].Color = FLinearColor::Green;
	AngS[2].Label = TEXT("Wz"); AngS[2].Color = FLinearColor(0.3f, 0.7f, 1.f, 1.f);

	ThrS.SetNum(4);
	GmbS.SetNum(4);
	PitchGmbS.SetNum(4);
	const FLinearColor MotorCols[4] = {
		FLinearColor(1.0f, 0.35f, 0.35f, 1.f),
		FLinearColor(0.35f, 1.0f, 0.45f, 1.f),
		FLinearColor(0.35f, 0.75f, 1.0f, 1.f),
		FLinearColor(1.0f, 0.85f, 0.25f, 1.f)
	};
	const TCHAR* SlotLbls[4] = { TEXT("FL"), TEXT("FR"), TEXT("BL"), TEXT("BR") };
	for (int32 m = 0; m < 4; ++m)
	{
		ThrS[m].Label = SlotLbls[m]; ThrS[m].Color = MotorCols[m];
		GmbS[m].Label = SlotLbls[m]; GmbS[m].Color = MotorCols[m];
		PitchGmbS[m].Label = SlotLbls[m]; PitchGmbS[m].Color = MotorCols[m];
	}

	RwdS.SetNum(2);
	RwdS[0].Label = TEXT("StepR"); RwdS[0].Color = FLinearColor::Yellow;
	RwdS[1].Label = TEXT("DistM"); RwdS[1].Color = FLinearColor(0.3f, 0.9f, 1.f, 1.f);

	for (const FDroneTelemetrySnapshot& S : Samples)
	{
		const float T = static_cast<float>(S.TimestampSec);
		SpeedS[0].Points.Add(FVector2D(T, S.WorldSpeedCmS));
		SpeedS[1].Points.Add(FVector2D(T, S.BodyLocalVelCmS.X));
		SpeedS[2].Points.Add(FVector2D(T, S.BodyLocalVelCmS.Y));
		SpeedS[3].Points.Add(FVector2D(T, S.BodyLocalVelCmS.Z));

		AttS[0].Points.Add(FVector2D(T, FMath::UnwindDegrees(S.BodyWorldRotDeg.Roll)));
		AttS[1].Points.Add(FVector2D(T, FMath::UnwindDegrees(S.BodyWorldRotDeg.Pitch)));
		AttS[2].Points.Add(FVector2D(T, FMath::UnwindDegrees(S.BodyWorldRotDeg.Yaw)));

		AngS[0].Points.Add(FVector2D(T, S.BodyLocalAngVelDegS.X));
		AngS[1].Points.Add(FVector2D(T, S.BodyLocalAngVelDegS.Y));
		AngS[2].Points.Add(FVector2D(T, S.BodyLocalAngVelDegS.Z));

		for (int32 m = 0; m < 4 && m < S.Thrusters.Num(); ++m)
		{
			ThrS[m].Points.Add(FVector2D(T, S.Thrusters[m].AppliedThrottle));
			GmbS[m].Points.Add(FVector2D(T, S.Thrusters[m].ActualGimbalDeg));
			PitchGmbS[m].Points.Add(FVector2D(T, S.Thrusters[m].ActualPitchGimbalDeg));
		}

		RwdS[0].Points.Add(FVector2D(T, S.LastStepReward));
		RwdS[1].Points.Add(FVector2D(T, S.TargetDistanceCm * 0.01f));
	}

	if (SpeedAndVelGraph) { SpeedAndVelGraph->ConfigureGraph(TEXT("Speed / Local Vel XYZ"), TEXT("cm/s"), ActiveTimeWindowSec, true, -500.f, 500.f); SpeedAndVelGraph->SetSeriesData(SpeedS, EventTimes); }
	if (AttitudeGraph)    { AttitudeGraph->ConfigureGraph(TEXT("Attitude R/P/Y"), TEXT("deg"), ActiveTimeWindowSec, false, -90.f, 90.f); AttitudeGraph->SetSeriesData(AttS, EventTimes); }
	if (AngVelGraph)      { AngVelGraph->ConfigureGraph(TEXT("Local AngVel XYZ"), TEXT("deg/s"), ActiveTimeWindowSec, true, -180.f, 180.f); AngVelGraph->SetSeriesData(AngS, EventTimes); }
	if (ThrottleGraph)    { ThrottleGraph->ConfigureGraph(TEXT("Applied Throttles"), TEXT("0..1"), ActiveTimeWindowSec, false, 0.f, 1.f); ThrottleGraph->SetSeriesData(ThrS, EventTimes); }
	if (GimbalGraph)      { GimbalGraph->ConfigureGraph(TEXT("Actual Yaw Gimbal Angles"), TEXT("deg"), ActiveTimeWindowSec, false, -20.f, 20.f); GimbalGraph->SetSeriesData(GmbS, EventTimes); }
	if (PitchGimbalGraph) { PitchGimbalGraph->ConfigureGraph(TEXT("Actual Pitch Gimbal Angles"), TEXT("deg"), ActiveTimeWindowSec, false, -20.f, 20.f); PitchGimbalGraph->SetSeriesData(PitchGmbS, EventTimes); }
	if (TrainingRewardGraph) { TrainingRewardGraph->ConfigureGraph(TEXT("StepReward / TargetDist(m)"), TEXT("val"), ActiveTimeWindowSec, true, -10.f, 10.f); TrainingRewardGraph->SetSeriesData(RwdS, EventTimes); }
}

void UDroneTelemetryDashboardWidget::OnClickedToggleMode() { SetDeveloperMode(!bDeveloperMode); }

void UDroneTelemetryDashboardWidget::OnClickedToggleView()
{
	if (SchematicWidget)
	{
		SchematicWidget->SetSideView(!SchematicWidget->bSideView);
		if (ViewButtonText)
		{
			ViewButtonText->SetText(FText::FromString(SchematicWidget->bSideView ? TEXT("View:Side") : TEXT("View:Top")));
		}
	}
}

void UDroneTelemetryDashboardWidget::OnClickedCycleWindow()
{
	if (ActiveTimeWindowSec < 15.f) SetTimeWindowSeconds(30.f);
	else if (ActiveTimeWindowSec < 45.f) SetTimeWindowSeconds(60.f);
	else SetTimeWindowSeconds(10.f);
}

void UDroneTelemetryDashboardWidget::OnClickedPause()
{
	if (BoundSampler.IsValid())
	{
		BoundSampler->bPaused = !BoundSampler->bPaused;
		if (PauseButtonText)
		{
			PauseButtonText->SetText(FText::FromString(BoundSampler->bPaused ? TEXT("Resume") : TEXT("Pause")));
		}
	}
}

void UDroneTelemetryDashboardWidget::OnClickedClear()
{
	if (BoundSampler.IsValid())
	{
		BoundSampler->ClearBuffers();
	}
}

void UDroneTelemetryDashboardWidget::OnClickedRecord()
{
	if (BoundSampler.IsValid())
	{
		if (BoundSampler->IsRecording())
		{
			BoundSampler->StopAndFlushRecording();
		}
		else
		{
			BoundSampler->StartRecording();
		}
		if (RecordButtonText)
		{
			RecordButtonText->SetText(FText::FromString(BoundSampler->IsRecording() ? TEXT("Rec:ON") : TEXT("Rec:OFF")));
		}
	}
}

void UDroneTelemetryDashboardWidget::OnClickedHide()
{
	SetDashboardVisible(false);
}
