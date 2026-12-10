#include "DroneReelHUD.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "Blueprint/WidgetTree.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Fonts/FontMeasure.h"
#include "Fonts/SlateFontInfo.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "TimerManager.h"
#include "Widgets/SLeafWidget.h"

namespace DroneReelHUDColors
{
	static const FLinearColor Panel(0.015f, 0.025f, 0.04f, 0.62f);
	static const FLinearColor PanelEdge(1.f, 1.f, 1.f, 0.08f);
	static const FLinearColor TextMain(0.93f, 0.96f, 1.f, 1.f);
	static const FLinearColor TextDim(0.62f, 0.70f, 0.78f, 1.f);
	static const FLinearColor Good(0.30f, 1.00f, 0.55f, 1.f);
	static const FLinearColor Warn(1.00f, 0.72f, 0.20f, 1.f);
	static const FLinearColor Bad(1.00f, 0.30f, 0.25f, 1.f);
	static const FLinearColor Track(1.f, 1.f, 1.f, 0.12f);
	static const FLinearColor Sky(0.12f, 0.32f, 0.55f, 0.75f);
	static const FLinearColor Ground(0.38f, 0.24f, 0.12f, 0.75f);
	static const FLinearColor ThrottleSeries[4] = {
		FLinearColor(0.25f, 0.85f, 1.f, 1.f),   // FL
		FLinearColor(1.f, 0.45f, 0.75f, 1.f),   // FR
		FLinearColor(0.55f, 1.f, 0.40f, 1.f),   // BL
		FLinearColor(1.f, 0.80f, 0.25f, 1.f) }; // BR
}

// ============================================================================
// Slate painter
// ============================================================================
class SDroneReelHUDLeaf : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SDroneReelHUDLeaf) {}
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs) {}

	void SetFrame(const FDroneReelHUDFrame& InFrame) { Frame = InFrame; }

	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(1920.f, 1080.f); }

	virtual int32 OnPaint(
		const FPaintArgs& Args,
		const FGeometry& Geo,
		const FSlateRect& MyCullingRect,
		FSlateWindowElementList& Out,
		int32 LayerId,
		const FWidgetStyle& InWidgetStyle,
		bool bParentEnabled) const override
	{
		FPainter P{ Geo, Out, LayerId, FMath::Max(Frame.UIScale, 0.1f) };
		const FVector2D Size = Geo.GetLocalSize();

		if (!Frame.bHasDrone)
		{
			if (Frame.bShowTitle)
			{
				P.Text(FVector2D(40.f, 32.f) * P.S, TEXT("REEL HUD: no drone bound"), P.Font("Bold", 14), DroneReelHUDColors::TextDim);
			}
			return P.Layer;
		}

		if (Frame.bShowTitle)       { PaintTitle(P); }
		if (Frame.bShowToasts)      { PaintToast(P, Size); }
		if (Frame.bShowThrusterPanel) { PaintThrusters(P, Size); }
		if (Frame.bShowAttitude)    { PaintAttitude(P, Size); }
		if (Frame.bShowStats)       { PaintStats(P, Size); }
		if (Frame.bShowGraphs)      { PaintGraphs(P, Size); }
		return P.Layer;
	}

private:
	FDroneReelHUDFrame Frame;

	/** Small immediate-mode drawing helper (local units, scaled by S). */
	struct FPainter
	{
		const FGeometry& Geo;
		FSlateWindowElementList& Out;
		int32 Layer;
		float S;

		const FSlateBrush* White() const { return FCoreStyle::Get().GetBrush(TEXT("GenericWhiteBox")); }

		FSlateFontInfo Font(const char* Style, int32 BaseSize) const
		{
			return FCoreStyle::GetDefaultFontStyle(Style, FMath::Max(1, FMath::RoundToInt(BaseSize * S)));
		}

		FVector2D Measure(const FString& Str, const FSlateFontInfo& F) const
		{
			return FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(Str, F);
		}

		void Box(const FVector2D& Pos, const FVector2D& Sz, const FLinearColor& Col)
		{
			FSlateDrawElement::MakeBox(Out, Layer++, Geo.ToPaintGeometry(Sz, FSlateLayoutTransform(Pos)),
				White(), ESlateDrawEffect::None, Col);
		}

		void Panel(const FVector2D& Pos, const FVector2D& Sz, const FLinearColor& Accent)
		{
			Box(Pos, Sz, DroneReelHUDColors::Panel);
			Box(Pos, FVector2D(3.f * S, Sz.Y), Accent * FLinearColor(1.f, 1.f, 1.f, 0.9f));
			Line(Pos + FVector2D(0.f, Sz.Y), Pos + Sz, DroneReelHUDColors::PanelEdge, 1.f);
		}

		void Line(const FVector2D& A, const FVector2D& B, const FLinearColor& Col, float Thick)
		{
			TArray<FVector2D> Pts;
			Pts.Add(A);
			Pts.Add(B);
			FSlateDrawElement::MakeLines(Out, Layer++, Geo.ToPaintGeometry(), Pts, ESlateDrawEffect::None, Col, true, Thick);
		}

		void Poly(const TArray<FVector2D>& Pts, const FLinearColor& Col, float Thick)
		{
			if (Pts.Num() >= 2)
			{
				FSlateDrawElement::MakeLines(Out, Layer++, Geo.ToPaintGeometry(), Pts, ESlateDrawEffect::None, Col, true, Thick);
			}
		}

		/** Screen-space arc: 0 deg = +X (right), angles increase clockwise (screen Y is down). */
		void Arc(const FVector2D& C, float R, float StartDeg, float SweepDeg, const FLinearColor& Col, float Thick)
		{
			if (FMath::Abs(SweepDeg) < 0.5f)
			{
				return;
			}
			const int32 Segs = FMath::Clamp(FMath::CeilToInt(FMath::Abs(SweepDeg) / 6.f), 2, 64);
			TArray<FVector2D> Pts;
			Pts.Reserve(Segs + 1);
			for (int32 i = 0; i <= Segs; ++i)
			{
				const float A = FMath::DegreesToRadians(StartDeg + SweepDeg * (static_cast<float>(i) / Segs));
				Pts.Add(C + FVector2D(FMath::Cos(A), FMath::Sin(A)) * R);
			}
			Poly(Pts, Col, Thick);
		}

		void Text(const FVector2D& Pos, const FString& Str, const FSlateFontInfo& F, const FLinearColor& Col)
		{
			const FVector2D Sz = Measure(Str, F) + FVector2D(4.f, 2.f);
			FSlateDrawElement::MakeText(Out, Layer++, Geo.ToPaintGeometry(Sz, FSlateLayoutTransform(Pos)),
				Str, F, ESlateDrawEffect::None, Col);
		}

		void TextCentered(const FVector2D& Center, const FString& Str, const FSlateFontInfo& F, const FLinearColor& Col)
		{
			const FVector2D Sz = Measure(Str, F);
			Text(Center - Sz * 0.5f, Str, F, Col);
		}
	};

	static FLinearColor WithAlpha(const FLinearColor& C, float A) { return FLinearColor(C.R, C.G, C.B, C.A * A); }

	// ------------------------------------------------------------------ Title + status chip
	void PaintTitle(FPainter& P) const
	{
		const float S = P.S;
		FVector2D Pos(40.f * S, 30.f * S);
		P.Box(Pos, FVector2D(4.f * S, 46.f * S), Frame.AccentColor);
		P.Text(Pos + FVector2D(14.f * S, -2.f * S), Frame.Title, P.Font("Bold", 20), DroneReelHUDColors::TextMain);
		P.Text(Pos + FVector2D(14.f * S, 28.f * S), Frame.Subtitle, P.Font("Regular", 10), DroneReelHUDColors::TextDim);

		const FSlateFontInfo ChipFont = P.Font("Bold", 11);
		const FVector2D ChipText = P.Measure(Frame.StatusText, ChipFont);
		const FVector2D ChipPos = Pos + FVector2D(14.f * S, 56.f * S);
		const FVector2D ChipSize = ChipText + FVector2D(26.f * S, 10.f * S);
		P.Box(ChipPos, ChipSize, WithAlpha(Frame.StatusColor, 0.18f));
		P.Box(ChipPos, FVector2D(ChipSize.Y * 0.35f, ChipSize.Y), Frame.StatusColor);
		P.Text(ChipPos + FVector2D(16.f * S, 5.f * S), Frame.StatusText, ChipFont, Frame.StatusColor);
	}

	// ------------------------------------------------------------------ Event toast
	void PaintToast(FPainter& P, const FVector2D& Size) const
	{
		if (Frame.ToastAlpha <= 0.01f || Frame.ToastText.IsEmpty())
		{
			return;
		}
		const float S = P.S;
		const FSlateFontInfo F = P.Font("Bold", 22);
		const FVector2D TextSz = P.Measure(Frame.ToastText, F);
		const FVector2D BoxSz = TextSz + FVector2D(56.f * S, 22.f * S);
		const FVector2D BoxPos(Size.X * 0.5f - BoxSz.X * 0.5f, 120.f * S);
		P.Box(BoxPos, BoxSz, WithAlpha(DroneReelHUDColors::Panel, Frame.ToastAlpha * 1.3f));
		P.Box(BoxPos, FVector2D(BoxSz.X, 3.f * S), WithAlpha(Frame.ToastColor, Frame.ToastAlpha));
		P.Text(BoxPos + FVector2D(28.f * S, 11.f * S), Frame.ToastText, F, WithAlpha(Frame.ToastColor, Frame.ToastAlpha));
	}

	// ------------------------------------------------------------------ Thruster cluster
	void PaintThrusters(FPainter& P, const FVector2D& Size) const
	{
		const float S = P.S;
		const FVector2D PanelSz(420.f * S, 360.f * S);
		const FVector2D Origin(32.f * S, Size.Y - 32.f * S - PanelSz.Y);
		P.Panel(Origin, PanelSz, Frame.AccentColor);

		P.Text(Origin + FVector2D(16.f * S, 10.f * S), TEXT("THRUSTERS"), P.Font("Bold", 12), DroneReelHUDColors::TextMain);
		const FString ActiveStr = FString::Printf(TEXT("%d / 4 ACTIVE"), Frame.OperationalThrusters);
		const FLinearColor ActiveCol = (Frame.OperationalThrusters >= 4) ? DroneReelHUDColors::Good : DroneReelHUDColors::Bad;
		const FSlateFontInfo SmallBold = P.Font("Bold", 10);
		P.Text(Origin + FVector2D(PanelSz.X - P.Measure(ActiveStr, SmallBold).X - 16.f * S, 12.f * S), ActiveStr, SmallBold, ActiveCol);
		P.Text(Origin + FVector2D(16.f * S, 30.f * S), TEXT("throttle ring  |  Y = yaw gimbal  |  P = pitch gimbal  |  arrow = thrust vector (top view)"),
			P.Font("Regular", 7), DroneReelHUDColors::TextDim);

		const FVector2D BodyC = Origin + FVector2D(PanelSz.X * 0.5f, 200.f * S);
		const float Dx = 120.f * S;
		const float Dy = 95.f * S;
		const FVector2D PodOffsets[4] = { FVector2D(-Dx, -Dy), FVector2D(Dx, -Dy), FVector2D(-Dx, Dy), FVector2D(Dx, Dy) }; // FL FR BL BR

		// Airframe
		for (int32 i = 0; i < 4; ++i)
		{
			P.Line(BodyC, BodyC + PodOffsets[i] * 0.72f, WithAlpha(DroneReelHUDColors::TextDim, 0.45f), 3.f * S);
		}
		{
			const float Hb = 18.f * S;
			TArray<FVector2D> Hull = { BodyC + FVector2D(0, -Hb * 1.3f), BodyC + FVector2D(Hb, 0), BodyC + FVector2D(0, Hb),
				BodyC + FVector2D(-Hb, 0), BodyC + FVector2D(0, -Hb * 1.3f) };
			P.Poly(Hull, DroneReelHUDColors::TextMain, 2.f * S);
			P.TextCentered(BodyC + FVector2D(0.f, -Hb * 2.2f), TEXT("FWD"), P.Font("Bold", 8), DroneReelHUDColors::TextDim);
			const float HealthW = 70.f * S;
			const FVector2D HB = BodyC + FVector2D(-HealthW * 0.5f, Hb * 1.8f);
			P.Box(HB, FVector2D(HealthW, 4.f * S), DroneReelHUDColors::Track);
			const FLinearColor HullCol = Frame.HullHealthFraction > 0.5f ? DroneReelHUDColors::Good
				: (Frame.HullHealthFraction > 0.2f ? DroneReelHUDColors::Warn : DroneReelHUDColors::Bad);
			P.Box(HB, FVector2D(HealthW * FMath::Clamp(Frame.HullHealthFraction, 0.f, 1.f), 4.f * S), HullCol);
			P.TextCentered(HB + FVector2D(HealthW * 0.5f, 12.f * S), FString::Printf(TEXT("HULL %d%%"),
				FMath::RoundToInt(Frame.HullHealthFraction * 100.f)), P.Font("Regular", 7), DroneReelHUDColors::TextDim);
		}

		const TArray<FDroneThrusterSlotSnapshot>& Slots = Frame.Snapshot.Thrusters;
		for (int32 i = 0; i < 4; ++i)
		{
			const FVector2D C = BodyC + PodOffsets[i];
			const bool bLeft = (i == 0 || i == 2);
			const float R = 36.f * S;
			const FString Name = (i == 0) ? TEXT("FL") : (i == 1) ? TEXT("FR") : (i == 2) ? TEXT("BL") : TEXT("BR");

			if (!Slots.IsValidIndex(i) || Slots[i].Status == EDroneSlotOperationalStatus::MissingConfigError)
			{
				P.Arc(C, R, 0.f, 360.f, DroneReelHUDColors::Track, 2.f * S);
				P.TextCentered(C, TEXT("N/A"), P.Font("Bold", 10), DroneReelHUDColors::TextDim);
				continue;
			}
			const FDroneThrusterSlotSnapshot& ThrSlot = Slots[i];

			if (ThrSlot.Status == EDroneSlotOperationalStatus::Detached)
			{
				P.Arc(C, R, 0.f, 360.f, DroneReelHUDColors::Bad, 2.5f * S);
				const float X = R * 0.55f;
				P.Line(C + FVector2D(-X, -X), C + FVector2D(X, X), DroneReelHUDColors::Bad, 4.f * S);
				P.Line(C + FVector2D(-X, X), C + FVector2D(X, -X), DroneReelHUDColors::Bad, 4.f * S);
				P.TextCentered(C + FVector2D(0.f, R + 14.f * S), FString::Printf(TEXT("%s  LOST"), *Name), P.Font("Bold", 10), DroneReelHUDColors::Bad);
				continue;
			}

			const bool bDegraded = ThrSlot.Status == EDroneSlotOperationalStatus::Degraded;
			const float Thr = FMath::Clamp(ThrSlot.AppliedThrottle, 0.f, 1.f);
			const FLinearColor RingCol = bDegraded ? DroneReelHUDColors::Warn
				: FLinearColor::LerpUsingHSV(Frame.AccentColor, DroneReelHUDColors::Warn, FMath::Clamp((Thr - 0.8f) / 0.2f, 0.f, 1.f));

			// Throttle ring: 270 deg sweep starting bottom-left, clockwise over the top.
			P.Arc(C, R, 135.f, 270.f, DroneReelHUDColors::Track, 6.f * S);
			P.Arc(C, R, 135.f, 270.f * Thr, RingCol, 6.f * S);
			P.TextCentered(C + FVector2D(0.f, -2.f * S), FString::Printf(TEXT("%d%%"), FMath::RoundToInt(Thr * 100.f)), P.Font("Bold", 14), DroneReelHUDColors::TextMain);
			P.TextCentered(C + FVector2D(0.f, 16.f * S), Name, P.Font("Bold", 8), DroneReelHUDColors::TextDim);

			// Thrust-vector arrow (top view): horizontal component of the live thrust direction, exaggerated.
			{
				const FVector Dir = ThrSlot.CurrentThrustDirLocal;
				const FVector2D Horiz(Dir.Y, -Dir.X); // +X forward = up, +Y right = right
				const float Mag = Horiz.Size();
				if (Mag > 0.01f)
				{
					const float Len = FMath::Min(Mag * Frame.ThrustVectorExaggeration, 1.2f) * R * 1.4f;
					const FVector2D U = Horiz / Mag;
					const FVector2D Tip = C + U * Len;
					const FVector2D Side(-U.Y, U.X);
					const FLinearColor ArrowCol = WithAlpha(DroneReelHUDColors::TextMain, 0.9f);
					P.Line(C, Tip, ArrowCol, 2.f * S);
					P.Line(Tip, Tip - U * 8.f * S + Side * 5.f * S, ArrowCol, 2.f * S);
					P.Line(Tip, Tip - U * 8.f * S - Side * 5.f * S, ArrowCol, 2.f * S);
				}
			}

			// Yaw gimbal bar (under the pod)
			{
				const float W = R * 2.f;
				const FVector2D B0 = C + FVector2D(-R, R + 10.f * S);
				P.Box(B0, FVector2D(W, 4.f * S), DroneReelHUDColors::Track);
				P.Box(B0 + FVector2D(W * 0.5f - 0.5f * S, -2.f * S), FVector2D(1.f * S, 8.f * S), DroneReelHUDColors::TextDim);
				const float N = FMath::Clamp(ThrSlot.ActualGimbalDeg / FMath::Max(ThrSlot.MaxGimbalDeg, 0.1f), -1.f, 1.f);
				P.Box(B0 + FVector2D(W * 0.5f * (1.f + N) - 3.f * S, -3.f * S), FVector2D(6.f * S, 10.f * S), Frame.AccentColor);
				P.Text(B0 + FVector2D(0.f, 8.f * S), FString::Printf(TEXT("Y %+.1f°"), ThrSlot.ActualGimbalDeg), P.Font("Regular", 8), DroneReelHUDColors::TextDim);
			}

			// Pitch gimbal bar (outer side of the pod)
			{
				const float H = R * 2.f;
				const float BarX = bLeft ? (C.X - R - 16.f * S) : (C.X + R + 12.f * S);
				const FVector2D B0(BarX, C.Y - R);
				P.Box(B0, FVector2D(4.f * S, H), DroneReelHUDColors::Track);
				P.Box(B0 + FVector2D(-2.f * S, H * 0.5f - 0.5f * S), FVector2D(8.f * S, 1.f * S), DroneReelHUDColors::TextDim);
				const float N = FMath::Clamp(ThrSlot.ActualPitchGimbalDeg / FMath::Max(ThrSlot.MaxPitchGimbalDeg, 0.1f), -1.f, 1.f);
				P.Box(B0 + FVector2D(-3.f * S, H * 0.5f * (1.f - N) - 3.f * S), FVector2D(10.f * S, 6.f * S), Frame.AccentColor);
				const FString PStr = FString::Printf(TEXT("P %+.1f°"), ThrSlot.ActualPitchGimbalDeg);
				const FSlateFontInfo PF = P.Font("Regular", 8);
				const float TextX = bLeft ? (BarX - P.Measure(PStr, PF).X + 4.f * S) : BarX;
				P.Text(FVector2D(TextX, C.Y - R - 16.f * S), PStr, PF, DroneReelHUDColors::TextDim);
			}

			if (bDegraded)
			{
				P.TextCentered(C + FVector2D(0.f, -R - 12.f * S), FString::Printf(TEXT("HP %d%%"), FMath::RoundToInt(ThrSlot.HealthFraction * 100.f)),
					P.Font("Bold", 8), DroneReelHUDColors::Warn);
			}
		}
	}

	// ------------------------------------------------------------------ Artificial horizon + heading strip
	void PaintAttitude(FPainter& P, const FVector2D& Size) const
	{
		const float S = P.S;
		const float R = 86.f * S;
		const FVector2D C(Size.X * 0.5f, Size.Y - 32.f * S - 30.f * S - R);

		// Disc fill as chords parallel to the horizon (sky above, ground below).
		const float HorizonAngle = FMath::DegreesToRadians(-Frame.RollDeg);
		const FVector2D U(FMath::Cos(HorizonAngle), FMath::Sin(HorizonAngle));   // along horizon
		const FVector2D N(-U.Y, U.X);                                            // toward "ground" when level
		const float PxPerDeg = R / 40.f;
		const float HorizonOffset = FMath::Clamp(Frame.PitchDeg * PxPerDeg, -R * 1.5f, R * 1.5f);
		const float Step = 2.f * S;
		for (float t = -R + Step * 0.5f; t < R; t += Step)
		{
			const float Half = FMath::Sqrt(FMath::Max(R * R - t * t, 0.f));
			const FVector2D Mid = C + N * t;
			P.Line(Mid - U * Half, Mid + U * Half, (t < HorizonOffset) ? DroneReelHUDColors::Sky : DroneReelHUDColors::Ground, Step + 0.6f);
		}

		// Horizon + pitch ladder
		auto Chord = [&](float Offset, float HalfLen, const FLinearColor& Col, float Thick)
		{
			if (FMath::Abs(Offset) >= R * 0.92f)
			{
				return;
			}
			const float MaxHalf = FMath::Sqrt(FMath::Max(R * R - Offset * Offset, 0.f));
			const float H = FMath::Min(HalfLen, MaxHalf);
			const FVector2D Mid = C + N * Offset;
			P.Line(Mid - U * H, Mid + U * H, Col, Thick);
		};
		Chord(HorizonOffset, R, DroneReelHUDColors::TextMain, 2.f * S);
		for (int32 Deg : { 10, 20, 30 })
		{
			Chord(HorizonOffset - Deg * PxPerDeg, (Deg == 20 ? 26.f : 16.f) * S, WithAlpha(DroneReelHUDColors::TextMain, 0.6f), 1.f * S);
			Chord(HorizonOffset + Deg * PxPerDeg, (Deg == 20 ? 26.f : 16.f) * S, WithAlpha(DroneReelHUDColors::TextMain, 0.6f), 1.f * S);
		}

		// Bezel, roll scale and pointer
		P.Arc(C, R, 0.f, 360.f, Frame.AccentColor, 2.f * S);
		for (int32 Tick : { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 })
		{
			const float A = FMath::DegreesToRadians(-90.f + Tick);
			const FVector2D Dir(FMath::Cos(A), FMath::Sin(A));
			const float Len = (Tick % 30 == 0) ? 10.f * S : 6.f * S;
			P.Line(C + Dir * R, C + Dir * (R + Len), DroneReelHUDColors::TextDim, 1.5f * S);
		}
		{
			const float A = FMath::DegreesToRadians(-90.f) + HorizonAngle;
			const FVector2D Dir(FMath::Cos(A), FMath::Sin(A));
			const FVector2D Side(-Dir.Y, Dir.X);
			const FVector2D Tip = C + Dir * (R - 2.f * S);
			const FVector2D Base = C + Dir * (R - 14.f * S);
			TArray<FVector2D> Tri = { Tip, Base + Side * 6.f * S, Base - Side * 6.f * S, Tip };
			P.Poly(Tri, DroneReelHUDColors::Warn, 2.f * S);
		}

		// Fixed aircraft symbol
		const FLinearColor Sym = DroneReelHUDColors::Warn;
		P.Line(C + FVector2D(-46.f * S, 0.f), C + FVector2D(-16.f * S, 0.f), Sym, 3.f * S);
		P.Line(C + FVector2D(-16.f * S, 0.f), C + FVector2D(-8.f * S, 8.f * S), Sym, 3.f * S);
		P.Line(C + FVector2D(16.f * S, 0.f), C + FVector2D(46.f * S, 0.f), Sym, 3.f * S);
		P.Line(C + FVector2D(16.f * S, 0.f), C + FVector2D(8.f * S, 8.f * S), Sym, 3.f * S);
		P.Box(C - FVector2D(2.5f * S, 2.5f * S), FVector2D(5.f * S, 5.f * S), Sym);

		const FString AttStr = FString::Printf(TEXT("ROLL %+.0f°    PITCH %+.0f°    TILT %.0f°"), Frame.RollDeg, Frame.PitchDeg, Frame.TiltDeg);
		P.TextCentered(C + FVector2D(0.f, R + 22.f * S), AttStr, P.Font("Bold", 10), DroneReelHUDColors::TextMain);

		// Heading-error strip (nose at centre, look-at / course marker relative to it)
		{
			const float W = 320.f * S;
			const FVector2D Left(C.X - W * 0.5f, C.Y - R - 46.f * S);
			P.Box(Left - FVector2D(8.f * S, 16.f * S), FVector2D(W + 16.f * S, 40.f * S), DroneReelHUDColors::Panel);
			P.Line(Left, Left + FVector2D(W, 0.f), DroneReelHUDColors::Track, 2.f * S);
			for (int32 Deg = -90; Deg <= 90; Deg += 15)
			{
				const float X = Left.X + W * 0.5f * (1.f + Deg / 90.f);
				const float Len = (Deg % 45 == 0) ? 9.f * S : 5.f * S;
				P.Line(FVector2D(X, Left.Y - Len), FVector2D(X, Left.Y), DroneReelHUDColors::TextDim, 1.f * S);
			}
			P.Line(FVector2D(Left.X + W * 0.5f, Left.Y - 12.f * S), FVector2D(Left.X + W * 0.5f, Left.Y + 6.f * S), Sym, 2.f * S);

			const float Err = FMath::Clamp(Frame.SignedHeadingErrorDeg, -90.f, 90.f);
			const float MX = Left.X + W * 0.5f * (1.f + Err / 90.f);
			const FLinearColor MarkCol = (FMath::Abs(Frame.SignedHeadingErrorDeg) < 10.f) ? DroneReelHUDColors::Good : Frame.AccentColor;
			const float D = 6.f * S;
			TArray<FVector2D> Diamond = { FVector2D(MX, Left.Y - D), FVector2D(MX + D, Left.Y), FVector2D(MX, Left.Y + D), FVector2D(MX - D, Left.Y), FVector2D(MX, Left.Y - D) };
			P.Poly(Diamond, MarkCol, 2.5f * S);
			P.TextCentered(FVector2D(C.X, Left.Y + 14.f * S), FString::Printf(TEXT("HEADING ERROR %+.0f°"), Frame.SignedHeadingErrorDeg),
				P.Font("Bold", 8), MarkCol);
		}
	}

	// ------------------------------------------------------------------ Big stat tiles
	void PaintStats(FPainter& P, const FVector2D& Size) const
	{
		const float S = P.S;
		const FVector2D TileSz(230.f * S, 60.f * S);
		FVector2D Pos(Size.X - 32.f * S - TileSz.X, 32.f * S);

		auto Tile = [&](const TCHAR* Label, const FString& Value, const TCHAR* Unit, const FLinearColor& ValueCol)
		{
			P.Panel(Pos, TileSz, Frame.AccentColor);
			P.Text(Pos + FVector2D(14.f * S, 6.f * S), Label, P.Font("Bold", 8), DroneReelHUDColors::TextDim);
			const FSlateFontInfo VF = P.Font("Bold", 22);
			P.Text(Pos + FVector2D(14.f * S, 20.f * S), Value, VF, ValueCol);
			P.Text(Pos + FVector2D(20.f * S + P.Measure(Value, VF).X, 31.f * S), Unit, P.Font("Regular", 11), DroneReelHUDColors::TextDim);
			Pos.Y += TileSz.Y + 8.f * S;
		};

		Tile(TEXT("SPEED"), FString::Printf(TEXT("%.1f"), Frame.SpeedMS), TEXT("m/s"), DroneReelHUDColors::TextMain);
		Tile(TEXT("DISTANCE TO TARGET"), FString::Printf(TEXT("%.1f"), Frame.DistanceM), TEXT("m"),
			Frame.DistanceM < 2.f ? DroneReelHUDColors::Good : DroneReelHUDColors::TextMain);
		Tile(TEXT("ALTITUDE"), FString::Printf(TEXT("%.1f"), Frame.AltitudeM), TEXT("m"), DroneReelHUDColors::TextMain);
		Tile(TEXT("TILT"), FString::Printf(TEXT("%.0f"), Frame.TiltDeg), TEXT("deg"),
			Frame.TiltDeg > 60.f ? DroneReelHUDColors::Bad : (Frame.TiltDeg > 35.f ? DroneReelHUDColors::Warn : DroneReelHUDColors::TextMain));
		if (Frame.RecoveringForSec >= 0.f)
		{
			Tile(TEXT("RECOVERING"), FString::Printf(TEXT("%.1f"), Frame.RecoveringForSec), TEXT("s"), DroneReelHUDColors::Warn);
		}
	}

	// ------------------------------------------------------------------ Sparklines
	void PaintGraphs(FPainter& P, const FVector2D& Size) const
	{
		const float S = P.S;
		const FVector2D GSz(330.f * S, 92.f * S);
		const float X = Size.X - 32.f * S - GSz.X;
		float Y = Size.Y - 32.f * S - GSz.Y;

		auto Graph = [&](const TCHAR* Label, const TArray<TArray<FVector2D>>& Series, const TArray<FLinearColor>& Colors,
			bool bAuto, float FixedMin, float FixedMax, const FString& ValueStr)
		{
			const FVector2D Pos(X, Y);
			P.Panel(Pos, GSz, Frame.AccentColor);
			P.Text(Pos + FVector2D(14.f * S, 5.f * S), Label, P.Font("Bold", 8), DroneReelHUDColors::TextDim);
			const FSlateFontInfo VF = P.Font("Bold", 10);
			P.Text(Pos + FVector2D(GSz.X - P.Measure(ValueStr, VF).X - 12.f * S, 4.f * S), ValueStr, VF, DroneReelHUDColors::TextMain);

			const FVector2D PlotPos = Pos + FVector2D(14.f * S, 24.f * S);
			const FVector2D PlotSz = GSz - FVector2D(26.f * S, 32.f * S);

			float MinV = FixedMin, MaxV = FixedMax;
			if (bAuto)
			{
				MinV = TNumericLimits<float>::Max();
				MaxV = TNumericLimits<float>::Lowest();
				for (const TArray<FVector2D>& Ser : Series)
				{
					for (const FVector2D& Pt : Ser)
					{
						MinV = FMath::Min(MinV, static_cast<float>(Pt.Y));
						MaxV = FMath::Max(MaxV, static_cast<float>(Pt.Y));
					}
				}
				if (MinV > MaxV) { MinV = 0.f; MaxV = 1.f; }
				MinV = FMath::Min(MinV, 0.f);
				MaxV = FMath::Max(MaxV, MinV + 1.f);
			}
			const float Range = FMath::Max(MaxV - MinV, KINDA_SMALL_NUMBER);
			const float Window = FMath::Max(Frame.HistoryWindowSec, 0.1f);

			P.Line(PlotPos + FVector2D(0.f, PlotSz.Y), PlotPos + PlotSz, DroneReelHUDColors::Track, 1.f);
			for (int32 s = 0; s < Series.Num(); ++s)
			{
				TArray<FVector2D> Pts;
				Pts.Reserve(Series[s].Num());
				for (const FVector2D& Pt : Series[s])
				{
					const float Tx = FMath::Clamp(1.f + static_cast<float>(Pt.X) / Window, 0.f, 1.f);
					const float Ty = FMath::Clamp((static_cast<float>(Pt.Y) - MinV) / Range, 0.f, 1.f);
					Pts.Add(PlotPos + FVector2D(Tx * PlotSz.X, (1.f - Ty) * PlotSz.Y));
				}
				P.Poly(Pts, Colors.IsValidIndex(s) ? Colors[s] : Frame.AccentColor, 1.6f * S);
			}
			Y -= GSz.Y + 8.f * S;
		};

		TArray<TArray<FVector2D>> ThrSeries;
		TArray<FLinearColor> ThrColors;
		for (int32 i = 0; i < 4; ++i)
		{
			ThrSeries.Add(Frame.ThrottleHistory[i]);
			ThrColors.Add(DroneReelHUDColors::ThrottleSeries[i]);
		}
		Graph(TEXT("THROTTLE  FL / FR / BL / BR"), ThrSeries, ThrColors, false, 0.f, 1.f, TEXT(""));
		Graph(TEXT("TILT (deg)"), { Frame.TiltHistory }, { DroneReelHUDColors::Warn }, false, 0.f, 90.f,
			FString::Printf(TEXT("%.0f"), Frame.TiltDeg));
		Graph(TEXT("SPEED (m/s)"), { Frame.SpeedHistory }, { DroneReelHUDColors::Good }, true, 0.f, 1.f,
			FString::Printf(TEXT("%.1f"), Frame.SpeedMS));
		Graph(TEXT("DISTANCE TO TARGET (m)"), { Frame.DistanceHistory }, { Frame.AccentColor }, true, 0.f, 1.f,
			FString::Printf(TEXT("%.1f"), Frame.DistanceM));
	}
};

// ============================================================================
// UDroneReelHUDCanvas
// ============================================================================
TSharedRef<SWidget> UDroneReelHUDCanvas::RebuildWidget()
{
	SlateLeaf = SNew(SDroneReelHUDLeaf);
	SlateLeaf->SetFrame(CachedFrame);
	return SlateLeaf.ToSharedRef();
}

void UDroneReelHUDCanvas::ReleaseSlateResources(bool bReleaseChildren)
{
	Super::ReleaseSlateResources(bReleaseChildren);
	SlateLeaf.Reset();
}

void UDroneReelHUDCanvas::SetFrame(const FDroneReelHUDFrame& InFrame)
{
	CachedFrame = InFrame;
	if (SlateLeaf.IsValid())
	{
		SlateLeaf->SetFrame(CachedFrame);
	}
}

// ============================================================================
// UDroneReelHUDWidget
// ============================================================================
TSharedRef<SWidget> UDroneReelHUDWidget::RebuildWidget()
{
	if (WidgetTree && WidgetTree->RootWidget == nullptr)
	{
		Canvas = WidgetTree->ConstructWidget<UDroneReelHUDCanvas>(UDroneReelHUDCanvas::StaticClass(), TEXT("ReelHUDCanvas"));
		WidgetTree->RootWidget = Canvas;
	}
	else if (WidgetTree && !Canvas)
	{
		// Blueprint subclass with its own designer tree: use (or append) a canvas found in it.
		Canvas = Cast<UDroneReelHUDCanvas>(WidgetTree->FindWidget(TEXT("ReelHUDCanvas")));
	}
	return Super::RebuildWidget();
}

void UDroneReelHUDWidget::NativeConstruct()
{
	Super::NativeConstruct();
	SetVisibility(bHUDShown ? ESlateVisibility::HitTestInvisible : ESlateVisibility::Collapsed);

	if (UWorld* World = GetWorld())
	{
		World->GetTimerManager().SetTimer(
			RefreshTimerHandle,
			this,
			&UDroneReelHUDWidget::RefreshHUD,
			1.f / FMath::Clamp(RefreshRateHz, 10.f, 120.f),
			true);
	}
}

void UDroneReelHUDWidget::NativeDestruct()
{
	if (UWorld* World = GetWorld())
	{
		World->GetTimerManager().ClearTimer(RefreshTimerHandle);
	}
	Super::NativeDestruct();
}

UDroneReelHUDWidget* UDroneReelHUDWidget::ShowReelHUD(UObject* WorldContextObject, ADronePawn* Drone,
	TSubclassOf<UDroneReelHUDWidget> WidgetClass, int32 ZOrder)
{
	UWorld* World = GEngine ? GEngine->GetWorldFromContextObject(WorldContextObject, EGetWorldErrorMode::LogAndReturnNull) : nullptr;
	APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
	if (!PC)
	{
		return nullptr;
	}

	UClass* ClassToUse = WidgetClass ? WidgetClass.Get() : UDroneReelHUDWidget::StaticClass();
	UDroneReelHUDWidget* Widget = CreateWidget<UDroneReelHUDWidget>(PC, ClassToUse);
	if (!Widget)
	{
		return nullptr;
	}
	if (Drone)
	{
		Widget->bAutoBindToViewTarget = false;
		Widget->BindToDrone(Drone);
	}
	Widget->AddToViewport(ZOrder);
	return Widget;
}

void UDroneReelHUDWidget::BindToDrone(ADronePawn* InDrone)
{
	if (BoundDrone.Get() == InDrone)
	{
		return;
	}
	BoundDrone = InDrone;
	ResetEventTracking();
	ClearHistory();
}

void UDroneReelHUDWidget::SetHUDVisible(bool bVisible)
{
	bHUDShown = bVisible;
	SetVisibility(bVisible ? ESlateVisibility::HitTestInvisible : ESlateVisibility::Collapsed);
}

void UDroneReelHUDWidget::ToggleHUD()
{
	SetHUDVisible(!bHUDShown);
}

void UDroneReelHUDWidget::ClearHistory()
{
	History.Reset();
}

void UDroneReelHUDWidget::NotifyExternalEvent(const FString& Message, FLinearColor Color, bool bStartRecoveryTimer)
{
	const UWorld* World = GetWorld();
	const float Now = World ? World->GetTimeSeconds() : 0.f;
	PushToast(Message, Color, Now);
	if (bStartRecoveryTimer)
	{
		StartRecoveryTimer(Now);
	}
}

void UDroneReelHUDWidget::ResetEventTracking()
{
	bHasPrevSample = false;
	bRecovering = false;
	StableSinceSec = -1.f;
	PrevHullHealth = -1.f;
	PrevTrainingDisturbanceTime = -1.f;
	PrevEpisodeTime = -1.f;
	for (int32 i = 0; i < 4; ++i)
	{
		PrevSlotStatus[i] = EDroneSlotOperationalStatus::Healthy;
		PrevSlotHealth[i] = 1.f;
	}
}

void UDroneReelHUDWidget::PushToast(const FString& Text, const FLinearColor& Color, float NowSec)
{
	ToastText = Text;
	ToastColor = Color;
	ToastStartSec = NowSec;
}

void UDroneReelHUDWidget::StartRecoveryTimer(float NowSec)
{
	bRecovering = true;
	RecoveryStartSec = NowSec;
	StableSinceSec = -1.f;
}

void UDroneReelHUDWidget::UpdateAutoBinding()
{
	if (!bAutoBindToViewTarget)
	{
		return;
	}
	APlayerController* PC = GetOwningPlayer();
	if (!PC)
	{
		return;
	}

	// The camera's view target, or the actor a (cine) camera is attached to, if that is a drone.
	AActor* Candidate = PC->GetViewTarget();
	for (int32 Depth = 0; Candidate && Depth < 4; ++Depth)
	{
		if (ADronePawn* Drone = Cast<ADronePawn>(Candidate))
		{
			BindToDrone(Drone);
			return;
		}
		Candidate = Candidate->GetAttachParentActor();
	}

	if (!BoundDrone.IsValid())
	{
		BindToDrone(Cast<ADronePawn>(PC->GetPawn()));
	}
}

void UDroneReelHUDWidget::DetectEvents(const FDroneTelemetrySnapshot& Snap, float HullHealth, float NowSec)
{
	if (!bHasPrevSample)
	{
		for (int32 i = 0; i < 4 && i < Snap.Thrusters.Num(); ++i)
		{
			PrevSlotStatus[i] = Snap.Thrusters[i].Status;
			PrevSlotHealth[i] = Snap.Thrusters[i].HealthFraction;
		}
		PrevHullHealth = HullHealth;
		PrevTrainingDisturbanceTime = Snap.DisturbanceTimestampSec;
		bHasPrevSample = true;
		return;
	}

	bool bToasted = false;
	for (int32 i = 0; i < 4 && i < Snap.Thrusters.Num(); ++i)
	{
		const FDroneThrusterSlotSnapshot& ThrSlot = Snap.Thrusters[i];
		const FString Name = ThrSlot.SlotShortName.ToString();
		if (ThrSlot.Status == EDroneSlotOperationalStatus::Detached && PrevSlotStatus[i] != EDroneSlotOperationalStatus::Detached)
		{
			PushToast(FString::Printf(TEXT("THRUSTER %s LOST"), *Name), FLinearColor(1.f, 0.3f, 0.25f, 1.f), NowSec);
			StartRecoveryTimer(NowSec);
			bToasted = true;
		}
		else if (!bToasted && ThrSlot.Status != EDroneSlotOperationalStatus::Detached && ThrSlot.HealthFraction < PrevSlotHealth[i] - 0.02f)
		{
			PushToast(FString::Printf(TEXT("THRUSTER %s HIT  -%d%%"), *Name,
				FMath::RoundToInt((PrevSlotHealth[i] - ThrSlot.HealthFraction) * 100.f)), FLinearColor(1.f, 0.72f, 0.2f, 1.f), NowSec);
			StartRecoveryTimer(NowSec);
			bToasted = true;
		}
		PrevSlotStatus[i] = ThrSlot.Status;
		PrevSlotHealth[i] = ThrSlot.HealthFraction;
	}

	if (!bToasted && PrevHullHealth >= 0.f && HullHealth < PrevHullHealth - 0.001f)
	{
		PushToast(FString::Printf(TEXT("IMPACT  |  HULL -%d%%"), FMath::Max(1, FMath::RoundToInt((PrevHullHealth - HullHealth) * 100.f))),
			FLinearColor(1.f, 0.72f, 0.2f, 1.f), NowSec);
		StartRecoveryTimer(NowSec);
		bToasted = true;
	}
	PrevHullHealth = HullHealth;

	// Training-manager disturbances (impulses that do no hull damage, recovery spawns).
	if (Snap.DisturbanceTimestampSec >= 0.f && !FMath::IsNearlyEqual(Snap.DisturbanceTimestampSec, PrevTrainingDisturbanceTime)
		&& Snap.ActiveDisturbanceType != NAME_None)
	{
		if (!bToasted)
		{
			const FString Type = Snap.ActiveDisturbanceType.ToString();
			const FString Msg = Type.Equals(TEXT("RecoverySpawn")) ? TEXT("TUMBLE RECOVERY")
				: Type.Equals(TEXT("Impulse")) ? TEXT("IMPACT")
				: Type.Equals(TEXT("ThrusterDetach")) ? TEXT("THRUSTER LOST")
				: Type.ToUpper();
			PushToast(Msg, FLinearColor(1.f, 0.72f, 0.2f, 1.f), NowSec);
		}
		StartRecoveryTimer(NowSec);
	}
	PrevTrainingDisturbanceTime = Snap.DisturbanceTimestampSec;
}

void UDroneReelHUDWidget::RefreshHUD()
{
	if (!Canvas)
	{
		return;
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	const float Now = World->GetTimeSeconds();

	UpdateAutoBinding();

	FDroneReelHUDFrame Frame;
	Frame.Title = Title;
	Frame.Subtitle = Subtitle;
	Frame.AccentColor = AccentColor;
	Frame.bShowTitle = bShowTitle;
	Frame.bShowThrusterPanel = bShowThrusterPanel;
	Frame.bShowAttitude = bShowAttitude;
	Frame.bShowStats = bShowStats;
	Frame.bShowGraphs = bShowGraphs;
	Frame.bShowToasts = bShowEventToasts;
	Frame.ThrustVectorExaggeration = ThrustVectorExaggeration;
	Frame.UIScale = UIScale;
	Frame.HistoryWindowSec = GraphWindowSec;

	ADronePawn* Drone = BoundDrone.Get();
	if (!Drone)
	{
		Canvas->SetFrame(Frame);
		return;
	}

	const FDroneTelemetrySnapshot Snap = FDroneTelemetryBuilderAndExporter::CaptureSnapshot(Drone, 0.0, SampleSeq++);
	const float HullHealth = FMath::Clamp(Drone->BodyHealth / FMath::Max(Drone->BodyMaxHealth, 1.f), 0.f, 1.f);

	// Training episode reset (episode time went backwards): forget old events and history so a reset is not
	// reported as "thruster restored" / a fake recovery.
	const bool bEpisodeRestarted = PrevEpisodeTime >= 0.f && Snap.EpisodeTimeSec + 0.5f < PrevEpisodeTime;
	if (bEpisodeRestarted)
	{
		ResetEventTracking();
		ClearHistory();
	}
	PrevEpisodeTime = Snap.EpisodeTimeSec;

	Frame.bHasDrone = true;
	Frame.Snapshot = Snap;
	Frame.SpeedMS = Snap.WorldSpeedCmS / 100.f;
	Frame.AltitudeM = Snap.BodyWorldPosCm.Z / 100.f;
	Frame.DistanceM = Snap.TargetDistanceCm / 100.f;
	Frame.TiltDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(static_cast<float>(-Snap.BodyLocalGravityDir.Z), -1.f, 1.f)));
	Frame.RollDeg = FRotator::NormalizeAxis(Snap.BodyWorldRotDeg.Roll);
	Frame.PitchDeg = FRotator::NormalizeAxis(Snap.BodyWorldRotDeg.Pitch);
	Frame.RollPitchRateDegS = FVector2D(Snap.BodyLocalAngVelDegS.X, Snap.BodyLocalAngVelDegS.Y).Size();
	Frame.SignedHeadingErrorDeg = FMath::RadiansToDegrees(FMath::Atan2(Snap.DesiredHeadingLocalDir.Y, Snap.DesiredHeadingLocalDir.X));
	Frame.HullHealthFraction = HullHealth;

	int32 Operational = 0;
	for (const FDroneThrusterSlotSnapshot& ThrSlot : Snap.Thrusters)
	{
		Operational += (ThrSlot.Status == EDroneSlotOperationalStatus::Healthy || ThrSlot.Status == EDroneSlotOperationalStatus::Degraded) ? 1 : 0;
	}
	Frame.OperationalThrusters = Operational;

	DetectEvents(Snap, HullHealth, Now);

	// Recovery timing: stable = low tilt and low roll/pitch rate held for StableHoldSec.
	if (bRecovering)
	{
		const bool bStable = Frame.TiltDeg < StableTiltDeg && Frame.RollPitchRateDegS < StableRateDegS;
		if (bStable)
		{
			if (StableSinceSec < 0.f)
			{
				StableSinceSec = Now;
			}
			if (Now - StableSinceSec >= StableHoldSec)
			{
				const float Duration = FMath::Max(StableSinceSec - RecoveryStartSec, 0.f);
				PushToast(FString::Printf(TEXT("STABILIZED IN %.1f s"), Duration), FLinearColor(0.3f, 1.f, 0.55f, 1.f), Now);
				bRecovering = false;
			}
		}
		else
		{
			StableSinceSec = -1.f;
		}
		if (bRecovering && Now - RecoveryStartSec > 20.f)
		{
			bRecovering = false; // give up silently
		}
	}

	// Status chip
	const int32 Lost = 4 - Operational;
	if (bRecovering)
	{
		Frame.RecoveringForSec = Now - RecoveryStartSec;
		Frame.StatusText = Lost > 0
			? FString::Printf(TEXT("RECOVERING  |  %d/4 THRUSTERS"), Operational)
			: FString(TEXT("RECOVERING"));
		Frame.StatusColor = FLinearColor(1.f, 0.72f, 0.2f, 1.f);
	}
	else if (Lost > 0)
	{
		Frame.StatusText = FString::Printf(TEXT("STABLE ON %d/4 THRUSTERS"), Operational);
		Frame.StatusColor = FLinearColor(1.f, 0.55f, 0.25f, 1.f);
	}
	else if (Frame.TiltDeg > 60.f)
	{
		Frame.StatusText = TEXT("UNSTABLE");
		Frame.StatusColor = FLinearColor(1.f, 0.3f, 0.25f, 1.f);
	}
	else
	{
		Frame.StatusText = TEXT("NOMINAL");
		Frame.StatusColor = FLinearColor(0.3f, 1.f, 0.55f, 1.f);
	}

	// Toast fade
	if (!ToastText.IsEmpty())
	{
		const float Age = Now - ToastStartSec;
		Frame.ToastText = ToastText;
		Frame.ToastColor = ToastColor;
		Frame.ToastAlpha = (Age < ToastHoldSec) ? 1.f : FMath::Clamp(1.f - (Age - ToastHoldSec) / 0.6f, 0.f, 1.f);
	}

	// History
	FHistorySample Sample;
	Sample.TimeSec = Now;
	Sample.DistanceM = Frame.DistanceM;
	Sample.SpeedMS = Frame.SpeedMS;
	Sample.TiltDeg = Frame.TiltDeg;
	for (int32 i = 0; i < 4; ++i)
	{
		Sample.Throttle[i] = Snap.Thrusters.IsValidIndex(i) ? Snap.Thrusters[i].AppliedThrottle : 0.f;
	}
	History.Add(Sample);
	const float Window = FMath::Max(GraphWindowSec, 1.f);
	int32 FirstValid = 0;
	while (FirstValid < History.Num() && Now - History[FirstValid].TimeSec > Window)
	{
		++FirstValid;
	}
	if (FirstValid > 0)
	{
		History.RemoveAt(0, FirstValid);
	}

	for (const FHistorySample& H : History)
	{
		const float T = H.TimeSec - Now;
		Frame.DistanceHistory.Add(FVector2D(T, H.DistanceM));
		Frame.SpeedHistory.Add(FVector2D(T, H.SpeedMS));
		Frame.TiltHistory.Add(FVector2D(T, H.TiltDeg));
		for (int32 i = 0; i < 4; ++i)
		{
			Frame.ThrottleHistory[i].Add(FVector2D(T, H.Throttle[i]));
		}
	}

	Canvas->SetFrame(Frame);
}
