package arm

import (
	"math"
	"testing"
	"time"

	"so_arm/internal/servo"
)

func TestStreamProfileSpeeds(t *testing.T) {
	sp := streamProfile{margin: 1.5, minDegS: 10}
	from := []float64{0, 0, 0}
	to := []float64{1 * math.Pi / 180, 0, -0.2 * math.Pi / 180} // 1° and 0.2° in one 20 ms tick
	got := sp.profiles(from, to, 20*time.Millisecond)
	want := []int{
		servo.DegPerSecToStepsPerSec(1.5 * 1 / 0.02),   // 75°/s
		servo.DegPerSecToStepsPerSec(10),               // still: the floor
		servo.DegPerSecToStepsPerSec(1.5 * 0.2 / 0.02), // 15°/s
	}
	for i := range want {
		if got[i].SpeedSteps != want[i] {
			t.Errorf("joint %d speed %d steps/s, want %d", i, got[i].SpeedSteps, want[i])
		}
		if got[i].AccUnits != 0 {
			t.Errorf("joint %d acc %d, want 0 (unlimited) when accelDegS2 is unset", i, got[i].AccUnits)
		}
	}
	if p := (streamProfile{margin: 1.5, accelDegS2: 500}).profiles(from, to, 0); p[0].SpeedSteps != 0 || p[0].AccUnits == 0 {
		t.Errorf("dt 0: got %+v, want max speed (0) and a set acceleration", p[0])
	}
}
