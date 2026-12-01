package servo

import "fmt"

// Gains is one servo's position-loop PID register triple. byte, not int, so a retune out of
// register range is a compile error rather than a silent truncation on the wire -- a D of
// 300 would reach the servo as 44, i.e. LESS damping than intended, which is the direction
// that breaks applyServoGains' write-order argument.
type Gains struct {
	P byte
	D byte
	I byte
	// Deadband is the CW and CCW position deadband in encoder counts (registers 26/27); 0
	// leaves the servo's own value. Wider than the stock 1 stops a gravity-free joint from
	// hunting while it holds, at the cost of up to that many counts of settle error.
	Deadband byte
}

// DefaultArmGains is the tuned per-joint gain table for arm servos 1-5, against a stock
// 32/32/0. A tuning value, not a hardware constant -- measured on ONE arm at 12.2-12.3 V.
// See docs/arm.md, "Servo gains", for the measurements, the stability ceiling, and the
// peak-current cost.
//
// Servo 6 (gripper) is deliberately absent: never characterized, and its lower stock P=16 is
// likely a deliberate soft-grasp choice.
var DefaultArmGains = map[int]Gains{
	1: {P: 32, D: 48, I: 0, Deadband: 3}, // shoulder pan -- gravity-free; D 32->48 nearly halves overshoot; deadband 3 stops hunting
	2: {P: 48, D: 64, I: 2},              // shoulder lift -- gravity-loaded; I halves the residual droop
	3: {P: 48, D: 64, I: 4},              // elbow         -- tolerates I=4 where the shoulder does not
	4: {P: 48, D: 64, I: 2},              // wrist flex
	5: {P: 48, D: 48, I: 0, Deadband: 3}, // wrist roll -- gravity-free, needs no integral term; deadband 3 stops hunting
}

// SmoothArmGains is the opt-in "smooth" profile: LeRobot's SO-101 follower gains (P16/D32/I0)
// on every arm servo, plus the tuned deadband on the gravity-free joints, which soft gains do
// not cure. Measured on one arm against DefaultArmGains (docs/arm.md, "Servo gains"): joint
// roughness halves or better, but droop grows 5-12x and the loaded joints lag 30-60 ms more.
var SmoothArmGains = map[int]Gains{
	1: {P: 16, D: 32, I: 0, Deadband: 3},
	2: {P: 16, D: 32, I: 0},
	3: {P: 16, D: 32, I: 0},
	4: {P: 16, D: 32, I: 0},
	5: {P: 16, D: 32, I: 0, Deadband: 3},
}

// ArmGainsFor returns the gain table for a servo_gain_profile name; "" means "tuned".
func ArmGainsFor(profile string) (map[int]Gains, error) {
	switch profile {
	case "", "tuned":
		return DefaultArmGains, nil
	case "smooth":
		return SmoothArmGains, nil
	}
	return nil, fmt.Errorf(`servo_gain_profile must be "tuned" or "smooth", got %q`, profile)
}
