package servocmd

import (
	"context"
	"fmt"
	"maps"

	"github.com/hipsterbrown/feetech-servo/feetech"
)

// Client implements ServoOps by sending the servo_* family through Do (an arm's DoCommand,
// local or remote): the inverse of HandleServoCommand. Condition flags arrive as text and are
// not converted back, so readings report none.
type Client struct {
	Do func(context.Context, map[string]any) (map[string]any, error)
}

var _ ServoOps = Client{}

func (c Client) send(ctx context.Context, command string, id int, args map[string]any) (map[string]any, error) {
	cmd := map[string]any{"command": command, "servo_id": id}
	maps.Copy(cmd, args)
	return c.Do(ctx, cmd)
}

func (c Client) MoveServoPercent(ctx context.Context, id int, percent float64, speed int) error {
	args := map[string]any{"percent": percent}
	if speed != 0 {
		args["speed"] = speed
	}
	_, err := c.send(ctx, CmdServoMove, id, args)
	return err
}

func (c Client) MoveServoRaw(ctx context.Context, id, raw int) error {
	_, err := c.send(ctx, CmdServoMove, id, map[string]any{"raw": raw})
	return err
}

func (c Client) ServoPositionPercent(ctx context.Context, id int) (float64, int, feetech.StatusError, error) {
	res, err := c.send(ctx, CmdServoPosition, id, nil)
	if err != nil {
		return 0, 0, 0, err
	}
	pct, ok := FloatArg(res, "percent")
	if !ok {
		return 0, 0, 0, fmt.Errorf("%s: response has no percent", CmdServoPosition)
	}
	raw, _ := NumArg(res, "raw")
	return pct, raw, 0, nil
}

func (c Client) StopServo(ctx context.Context, id int) error {
	_, err := c.send(ctx, CmdServoStop, id, nil)
	return err
}

func (c Client) WaitForServosToStop(ctx context.Context, ids []int, timeoutMs int) error {
	id, err := oneServo(ids)
	if err != nil {
		return err
	}
	_, err = c.send(ctx, CmdServoWaitStop, id, map[string]any{"timeout_ms": timeoutMs})
	return err
}

func (c Client) AnyServoMoving(ctx context.Context, ids []int) (bool, feetech.StatusError, error) {
	id, err := oneServo(ids)
	if err != nil {
		return false, 0, err
	}
	res, err := c.send(ctx, CmdServoMoving, id, nil)
	if err != nil {
		return false, 0, err
	}
	moving, ok := res["moving"].(bool)
	if !ok {
		return false, 0, fmt.Errorf("%s: response has no moving", CmdServoMoving)
	}
	return moving, 0, nil
}

func (c Client) SetServoTorque(ctx context.Context, id int, enable bool) error {
	_, err := c.send(ctx, CmdServoTorque, id, map[string]any{"enable": enable})
	return err
}

func oneServo(ids []int) (int, error) {
	if len(ids) != 1 {
		return 0, fmt.Errorf("servo_* commands address one servo, got %v", ids)
	}
	return ids[0], nil
}
