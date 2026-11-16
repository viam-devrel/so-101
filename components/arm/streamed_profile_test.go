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
	got := sp.profiles(from, to, 20*time.Millisecond, nil)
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
	if p := (streamProfile{margin: 1.5, accelDegS2: 500}).profiles(from, to, 0, nil); p[0].SpeedSteps != 0 || p[0].AccUnits == 0 {
		t.Errorf("dt 0: got %+v, want max speed (0) and a set acceleration", p[0])
	}
}

func TestStreamProfileVelocities(t *testing.T) {
	sp := streamProfile{margin: 1.5, minDegS: 10}
	from := []float64{0, 0, 0}
	to := []float64{1 * math.Pi / 180, 0, 0}
	dt := 20 * time.Millisecond
	deg := math.Pi / 180
	// 40, 0 and -4 deg/s targets: margin x |v|, the floor, and the floor again (sign ignored).
	got := sp.profiles(from, to, dt, []float64{40 * deg, 0, -4 * deg})
	want := []int{
		servo.DegPerSecToStepsPerSec(60),
		servo.DegPerSecToStepsPerSec(10),
		servo.DegPerSecToStepsPerSec(10),
	}
	for i := range want {
		if got[i].SpeedSteps != want[i] {
			t.Errorf("joint %d speed %d steps/s, want %d", i, got[i].SpeedSteps, want[i])
		}
	}
	// dt 0 still uses velocities: they do not depend on the interval.
	if p := sp.profiles(from, to, 0, []float64{40 * deg, 0, 0}); p[0].SpeedSteps != want[0] {
		t.Errorf("dt 0 with velocities: speed %d, want %d", p[0].SpeedSteps, want[0])
	}
	// Wrong length falls back to the dq/dt estimate, identical to nil.
	base := sp.profiles(from, to, dt, nil)
	// A non-finite velocity falls back per joint; finite joints keep theirs.
	nf := sp.profiles(from, to, dt, []float64{math.NaN(), math.Inf(1), -4 * deg})
	if nf[0] != base[0] || nf[1] != base[1] || nf[2].SpeedSteps != want[2] {
		t.Errorf("non-finite velocities: %+v, want joints 0,1 = %+v,%+v and joint 2 floor", nf, base[0], base[1])
	}
	for _, bad := range [][]float64{{}, {40 * deg}, {1, 2, 3, 4}} {
		g := sp.profiles(from, to, dt, bad)
		for i := range base {
			if g[i] != base[i] {
				t.Errorf("vel len %d joint %d: %+v, want dq/dt path %+v", len(bad), i, g[i], base[i])
			}
		}
	}
}
