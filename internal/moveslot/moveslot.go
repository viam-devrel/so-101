// Package moveslot serializes a gripper's motion calls so the newest one always wins.
//
// rdk's operation.SingleOperationManager lets any waiter interrupt whoever holds its slot, so
// with three overlapping calls an older waiter can cancel the newest before its goal is written
// and then find itself stale, leaving nobody to send the newest target. Here a call only ever
// cancels calls older than itself.
package moveslot

import (
	"context"
	"sync"
	"sync/atomic"
)

// Slot is the latest-wins motion slot. The zero value is ready to use.
type Slot struct {
	inFlight atomic.Int32
	seq      atomic.Uint64
	mu       sync.Mutex
	cur      *move
}

type move struct {
	cancel context.CancelFunc
	done   chan struct{}
}

// Begin starts a motion call. It cancels the current call and waits for it to exit, or
// returns context.Canceled without starting if a newer call or Stop has already arrived.
// The caller must call finish when its move is over.
func (s *Slot) Begin(ctx context.Context) (context.Context, func(), error) {
	s.inFlight.Add(1)
	seq := s.seq.Add(1)
	s.mu.Lock()
	if s.seq.Load() != seq {
		s.mu.Unlock()
		s.inFlight.Add(-1)
		return nil, nil, context.Canceled
	}
	prev := s.cur
	ctx, cancel := context.WithCancel(ctx)
	m := &move{cancel: cancel, done: make(chan struct{})}
	s.cur = m
	s.mu.Unlock()

	finish := func() {
		cancel()
		s.mu.Lock()
		if s.cur == m {
			s.cur = nil
		}
		s.mu.Unlock()
		close(m.done)
		s.inFlight.Add(-1)
	}
	if prev != nil {
		prev.cancel()
		select {
		case <-prev.done:
		case <-ctx.Done():
			finish()
			return nil, nil, ctx.Err()
		}
	}
	return ctx, finish, nil
}

// Stop makes every call that has not started yet stale, cancels the current call and waits
// for it to exit.
func (s *Slot) Stop(ctx context.Context) error {
	s.seq.Add(1)
	s.mu.Lock()
	m := s.cur
	s.mu.Unlock()
	if m == nil {
		return nil
	}
	m.cancel()
	select {
	case <-m.done:
		return nil
	case <-ctx.Done():
		return ctx.Err()
	}
}

// InFlight reports whether any motion call has begun and not yet finished, including one
// still waiting to take over from the previous call.
func (s *Slot) InFlight() bool {
	return s.inFlight.Load() > 0
}

// Seq returns how many calls and Stops have entered, for tests that order concurrent callers.
func (s *Slot) Seq() uint64 {
	return s.seq.Load()
}
