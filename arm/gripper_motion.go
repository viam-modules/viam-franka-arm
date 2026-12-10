package arm

import (
	"context"
	"sync"
	"sync/atomic"
)

// gripperMotion runs one blocking gripper motion at a time. A new motion supersedes the
// one in flight, and cancelling ctx or calling cancel interrupts it via stop.
type gripperMotion struct {
	mu       sync.Mutex // guards cancelFn
	running  sync.Mutex // held for the whole of a motion
	cancelFn context.CancelFunc
	moving   atomic.Bool
}

// do cancels any motion in flight, waits for it to return, then runs move. stop is
// called if ctx is cancelled (or the motion superseded or cancelled) before move returns.
func (m *gripperMotion) do(ctx context.Context, move func() error, stop func() error) error {
	ctx, cancel := context.WithCancel(ctx)
	defer cancel()
	m.mu.Lock()
	if m.cancelFn != nil {
		m.cancelFn()
	}
	m.cancelFn = cancel
	m.mu.Unlock()

	m.running.Lock()
	defer m.running.Unlock()
	if err := ctx.Err(); err != nil {
		return err // superseded while waiting for the previous motion
	}
	m.moving.Store(true)
	defer m.moving.Store(false)

	finished, watcherDone := make(chan struct{}), make(chan struct{})
	go func() {
		defer close(watcherDone)
		select {
		case <-ctx.Done():
			_ = stop()
		case <-finished:
		}
	}()
	err := move()
	close(finished)
	<-watcherDone // a late stop must not reach the next motion
	if err != nil && ctx.Err() != nil {
		return ctx.Err() // interrupted by stop
	}
	return err
}

// cancel interrupts the motion in flight, if any.
func (m *gripperMotion) cancel() {
	m.mu.Lock()
	defer m.mu.Unlock()
	if m.cancelFn != nil {
		m.cancelFn()
	}
}
