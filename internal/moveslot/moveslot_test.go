package moveslot

import (
	"context"
	"testing"
	"time"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"
	"go.uber.org/goleak"
)

func TestMain(m *testing.M) {
	goleak.VerifyTestMain(m)
}

func begin(ctx context.Context, s *Slot) <-chan func() {
	out := make(chan func(), 1)
	go func() {
		_, finish, err := s.Begin(ctx)
		if err != nil {
			close(out)
			return
		}
		out <- finish
	}()
	return out
}

// A call that gives up waiting because its own ctx ended must keep holding the slot until the
// move it was replacing exits, or a newer call could write before that older move does.
func TestGivingUpHoldsTheSlotUntilThePreviousMoveExits(t *testing.T) {
	var s Slot
	_, finishA, err := s.Begin(context.Background())
	require.NoError(t, err)

	ctxB, cancelB := context.WithCancel(context.Background())
	b := begin(ctxB, &s)
	require.Eventually(t, func() bool { return s.Seq() == 2 }, time.Second, time.Millisecond)
	time.Sleep(10 * time.Millisecond)
	cancelB()
	_, ok := <-b
	assert.False(t, ok, "B gives up with an error")

	c := begin(context.Background(), &s)
	select {
	case <-c:
		t.Fatal("C must wait until A has exited")
	case <-time.After(50 * time.Millisecond):
	}
	assert.True(t, s.InFlight())

	finishA()
	finishC, ok := <-c
	require.True(t, ok, "C takes over once A has exited")
	finishC()
	assert.False(t, s.InFlight())
	require.NoError(t, s.Close(context.Background()))
}

func TestCloseCancelsTheCurrentCall(t *testing.T) {
	var s Slot
	ctx, finish, err := s.Begin(context.Background())
	require.NoError(t, err)
	go func() {
		<-ctx.Done()
		finish()
	}()
	require.NoError(t, s.Close(context.Background()))
	assert.ErrorIs(t, ctx.Err(), context.Canceled)
	assert.False(t, s.InFlight())
}
